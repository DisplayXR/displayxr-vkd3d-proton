/*
 * Copyright 2026 DisplayXR stereo fork
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA 02110-1301, USA
 */

#define VKD3D_DBG_CHANNEL VKD3D_DBG_CHANNEL_API

#include "stereo_heap.h"
#include "vkd3d_spinlock.h"

/* See stereo_heap.h for the model. */

struct vkd3d_stereo_heap_entry
{
    struct d3d12_descriptor_heap *heap;
    const uint8_t *base;
    /* Payload of slot 0 as embedded CPU handles see it (host_allocation, plus the red zone on
     * a shader-visible EXT_descriptor_heap heap): slot = (payload - slot0) / cbv_srv_uav_size.
     * NULL on the non-embedded models, whose VAs decode to heap + offset directly. */
    const uint8_t *slot0;
    size_t half;
};

/* Process-global registry of heaps that carry a shadow half. Shader-visible heaps are
 * few, staging heaps can be hundreds, and every descriptor write does one lookup, so this
 * is a linear scan under a spinlock: good enough for M4a, replace with a sorted array +
 * binary search if it ever shows up in a profile. */
static spinlock_t vkd3d_stereo_heap_registry_lock;
static struct vkd3d_stereo_heap_entry *vkd3d_stereo_heap_registry;
static size_t vkd3d_stereo_heap_registry_count;
static size_t vkd3d_stereo_heap_registry_size;

/* Set UAV-bitmap bits summed over every registered heap. While it is zero (no stereo texture
 * UAV lives in any heap, the usual state), a clearing write skips the registry lookup. */
static uint32_t vkd3d_stereo_heap_uav_marks_total;

bool vkd3d_stereo_heap_model_supported(struct d3d12_device *device)
{
    if (d3d12_device_use_descriptor_heap(device) || d3d12_device_uses_descriptor_buffers(device))
        return true;

    FIXME_ONCE("stereo: heap model legacy descriptor sets unsupported, CBV_SRV_UAV heaps get no shadow half.\n");
    return false;
}

VkDeviceSize vkd3d_stereo_heap_compute_half(struct d3d12_device *device,
        const D3D12_DESCRIPTOR_HEAP_DESC *desc, VkDeviceSize first_image_size)
{
    VkDeviceSize alignment;

    if (!device->stereo.enabled)
        return 0;
    if (desc->Type != D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV)
        return 0;
    if (!vkd3d_stereo_heap_model_supported(device))
        return 0;

    /* base + half must itself be a legal heap / descriptor buffer binding address,
     * and every shadow payload must keep the alignment of its eye-0 twin. */
    alignment = device->bindless_state.cbv_srv_uav_size;
    alignment = max(alignment, device->device_info.properties2.properties.limits.nonCoherentAtomSize);
    if (d3d12_device_use_descriptor_heap(device))
        alignment = max(alignment, device->device_info.descriptor_heap_properties.resourceHeapAlignment);
    else
        alignment = max(alignment, device->device_info.descriptor_buffer_properties.descriptorBufferOffsetAlignment);
    /* Non-temporal payload copies assume 16 byte alignment; 64 keeps cache lines whole. */
    alignment = max(alignment, 64u);

    return align64(first_image_size, alignment);
}

void vkd3d_stereo_heap_register(struct d3d12_descriptor_heap *heap)
{
    struct vkd3d_stereo_heap_entry *entry;
    size_t words;

    if (!heap->stereo_half || !heap->descriptor_buffer.host_allocation)
        return;

    /* UAV bitmap: desc.NumDescriptors bits, all clear. Without it (allocation failure) the
     * classifier sees no stereo UAV in this heap and a dispatch writing a stereo texture
     * through it runs once; VKD3D_STEREO_DISPATCH_REPLAY=all is the way around that. */
    words = (heap->desc.NumDescriptors + 31u) / 32u;
    if (!words)
        words = 1;
    if (!(heap->stereo_uav_bitmap = vkd3d_calloc(words, sizeof(*heap->stereo_uav_bitmap))))
        ERR("stereo: failed to allocate the UAV bitmap of descriptor heap %p (%u slots).\n",
                heap, heap->desc.NumDescriptors);
    heap->stereo_uav_count = 0;

    spinlock_acquire(&vkd3d_stereo_heap_registry_lock);
    if (vkd3d_array_reserve((void **)&vkd3d_stereo_heap_registry, &vkd3d_stereo_heap_registry_size,
            vkd3d_stereo_heap_registry_count + 1, sizeof(*vkd3d_stereo_heap_registry)))
    {
        entry = &vkd3d_stereo_heap_registry[vkd3d_stereo_heap_registry_count++];
        entry->heap = heap;
        entry->base = heap->descriptor_buffer.host_allocation;
        entry->half = heap->stereo_half;
        /* cpu_va is final here (d3d12_descriptor_heap_create registers after setting it);
         * the same decode the per-descriptor writes use strips its metadata twiddle bits. */
        entry->slot0 = d3d12_device_use_embedded_mutable_descriptors(heap->device) ?
                d3d12_desc_decode_embedded_resource_va(heap->cpu_va.ptr).payload : NULL;
    }
    else
    {
        /* Writes into this heap will then only reach eye 0; eye 1 reads zero / null
         * descriptors. Loud, but not fatal. */
        ERR("stereo: failed to register descriptor heap %p, shadow half will stay stale.\n", heap);
    }
    spinlock_release(&vkd3d_stereo_heap_registry_lock);
}

void vkd3d_stereo_heap_unregister(struct d3d12_descriptor_heap *heap)
{
    const uint8_t *base = heap->descriptor_buffer.host_allocation;
    size_t i;

    if (!heap->stereo_half || !base)
        return;

    spinlock_acquire(&vkd3d_stereo_heap_registry_lock);
    for (i = 0; i < vkd3d_stereo_heap_registry_count; i++)
    {
        if (vkd3d_stereo_heap_registry[i].base == base)
        {
            vkd3d_stereo_heap_registry[i] = vkd3d_stereo_heap_registry[--vkd3d_stereo_heap_registry_count];
            break;
        }
    }

    if (!vkd3d_stereo_heap_registry_count)
    {
        vkd3d_free(vkd3d_stereo_heap_registry);
        vkd3d_stereo_heap_registry = NULL;
        vkd3d_stereo_heap_registry_size = 0;
    }
    spinlock_release(&vkd3d_stereo_heap_registry_lock);

    /* The heap's marks leave the process-wide total with it. */
    if (heap->stereo_uav_count)
        vkd3d_atomic_uint32_sub(&vkd3d_stereo_heap_uav_marks_total, heap->stereo_uav_count,
                vkd3d_memory_order_relaxed);
    heap->stereo_uav_count = 0;
    vkd3d_free(heap->stereo_uav_bitmap);
    heap->stereo_uav_bitmap = NULL;
}

/* Embedded CPU handles: payload pointer -> owning heap + slot through the registry.
 * False for an unknown pointer and for a slot past desc.NumDescriptors (meta descriptors,
 * the universal null slot, the reserved range). */
static bool vkd3d_stereo_heap_locate_payload(const void *payload,
        struct d3d12_descriptor_heap **heap, uint32_t *slot)
{
    const uint8_t *ptr = payload;
    struct d3d12_descriptor_heap *found = NULL;
    size_t index = 0;
    size_t i;

    spinlock_acquire(&vkd3d_stereo_heap_registry_lock);
    for (i = 0; i < vkd3d_stereo_heap_registry_count; i++)
    {
        const struct vkd3d_stereo_heap_entry *entry = &vkd3d_stereo_heap_registry[i];
        if (ptr >= entry->base && ptr < entry->base + entry->half && entry->slot0 && ptr >= entry->slot0)
        {
            found = entry->heap;
            index = (size_t)(ptr - entry->slot0) / found->device->bindless_state.cbv_srv_uav_size;
            break;
        }
    }
    spinlock_release(&vkd3d_stereo_heap_registry_lock);

    if (!found || index >= found->desc.NumDescriptors)
        return false;

    *heap = found;
    *slot = (uint32_t)index;
    return true;
}

/* Any CBV_SRV_UAV CPU handle -> owning heap + slot, on every heap model. False when the heap
 * carries no bitmap (no shadow half) or the slot is out of range. */
static bool vkd3d_stereo_heap_locate_va(struct d3d12_device *device, vkd3d_cpu_descriptor_va_t va,
        struct d3d12_descriptor_heap **heap, uint32_t *slot)
{
    struct d3d12_desc_split split;

    if (d3d12_device_use_embedded_mutable_descriptors(device))
    {
        if (!vkd3d_stereo_heap_locate_payload(d3d12_desc_decode_embedded_resource_va(va).payload, heap, slot))
            return false;
    }
    else
    {
        split = d3d12_desc_decode_va(va);
        if (split.offset >= split.heap->desc.NumDescriptors)
            return false;
        *heap = split.heap;
        *slot = split.offset;
    }

    return !!(*heap)->stereo_uav_bitmap;
}

static bool vkd3d_stereo_heap_bitmap_read(const struct d3d12_descriptor_heap *heap, uint32_t slot)
{
    /* Descriptor writes race with each other only on distinct slots, and a dispatch recorded
     * against a slot being rewritten is an application race; a plain load is enough. */
    return (heap->stereo_uav_bitmap[slot >> 5] >> (slot & 31u)) & 1u;
}

static void vkd3d_stereo_heap_bitmap_write(struct d3d12_descriptor_heap *heap, uint32_t slot, bool value)
{
    uint32_t *word = &heap->stereo_uav_bitmap[slot >> 5];
    uint32_t bit = 1u << (slot & 31u);
    uint32_t old;

    /* Slots of one word are written concurrently from different threads. */
    if (value)
    {
        old = vkd3d_atomic_uint32_or(word, bit, vkd3d_memory_order_relaxed);
        if (!(old & bit))
        {
            vkd3d_atomic_uint32_increment(&heap->stereo_uav_count, vkd3d_memory_order_relaxed);
            vkd3d_atomic_uint32_increment(&vkd3d_stereo_heap_uav_marks_total, vkd3d_memory_order_relaxed);
        }
    }
    else
    {
        old = vkd3d_atomic_uint32_and(word, ~bit, vkd3d_memory_order_relaxed);
        if (old & bit)
        {
            vkd3d_atomic_uint32_decrement(&heap->stereo_uav_count, vkd3d_memory_order_relaxed);
            vkd3d_atomic_uint32_decrement(&vkd3d_stereo_heap_uav_marks_total, vkd3d_memory_order_relaxed);
        }
    }
}

void vkd3d_stereo_heap_mark_uav(struct d3d12_device *device, vkd3d_cpu_descriptor_va_t desc_va, bool stereo_uav)
{
    struct d3d12_descriptor_heap *heap;
    uint32_t slot;

    if (!device->stereo.enabled)
        return;

    /* Clearing is what almost every write does; with no mark anywhere there is nothing to clear. */
    if (!stereo_uav && !vkd3d_atomic_uint32_load_explicit(&vkd3d_stereo_heap_uav_marks_total,
            vkd3d_memory_order_relaxed))
        return;

    if (!vkd3d_stereo_heap_locate_va(device, desc_va, &heap, &slot))
        return;

    vkd3d_stereo_heap_bitmap_write(heap, slot, stereo_uav);
}

void vkd3d_stereo_heap_copy_uav_marks_split(struct d3d12_device *device,
        struct d3d12_descriptor_heap *dst_heap, uint32_t dst_offset,
        const struct d3d12_descriptor_heap *src_heap, uint32_t src_offset, unsigned int count)
{
    bool src_marked;
    unsigned int i;

    if (!device->stereo.enabled || !dst_heap || !dst_heap->stereo_uav_bitmap)
        return;

    src_marked = src_heap && src_heap->stereo_uav_bitmap && src_heap->stereo_uav_count &&
            src_offset < src_heap->desc.NumDescriptors;
    /* Nothing to bring in and nothing to clear. */
    if (!src_marked && !dst_heap->stereo_uav_count)
        return;

    if (dst_offset >= dst_heap->desc.NumDescriptors)
        return;
    count = min(count, dst_heap->desc.NumDescriptors - dst_offset);

    for (i = 0; i < count; i++)
    {
        bool value = src_marked && src_offset + i < src_heap->desc.NumDescriptors &&
                vkd3d_stereo_heap_bitmap_read(src_heap, src_offset + i);
        vkd3d_stereo_heap_bitmap_write(dst_heap, dst_offset + i, value);
    }
}

void vkd3d_stereo_heap_copy_uav_marks(struct d3d12_device *device,
        vkd3d_cpu_descriptor_va_t dst_va, vkd3d_cpu_descriptor_va_t src_va, unsigned int count)
{
    struct d3d12_descriptor_heap *dst_heap, *src_heap;
    uint32_t dst_slot, src_slot;

    if (!device->stereo.enabled || !count)
        return;

    /* No mark anywhere: the source bits are clear and so are the destination's. */
    if (!vkd3d_atomic_uint32_load_explicit(&vkd3d_stereo_heap_uav_marks_total, vkd3d_memory_order_relaxed))
        return;

    if (!vkd3d_stereo_heap_locate_va(device, dst_va, &dst_heap, &dst_slot))
        return;

    if (!vkd3d_stereo_heap_locate_va(device, src_va, &src_heap, &src_slot))
    {
        src_heap = NULL;
        src_slot = 0;
    }

    vkd3d_stereo_heap_copy_uav_marks_split(device, dst_heap, dst_slot, src_heap, src_slot, count);
}

bool vkd3d_stereo_heap_uav_range_has_stereo(const struct d3d12_descriptor_heap *heap,
        uint32_t first_slot, uint32_t count)
{
    uint32_t first_word, last_word, num, end, mask, i;
    const uint32_t *bitmap;

    /* Plain loads: the classifier runs on the recording thread against descriptors the
     * application must have finished writing before the dispatch. */
    if (!heap || !(bitmap = heap->stereo_uav_bitmap) || !heap->stereo_uav_count)
        return false;

    num = heap->desc.NumDescriptors;
    if (!count || first_slot >= num)
        return false;

    /* Exclusive end; an unbounded range (UINT32_MAX) and an over-long one run to the heap end. */
    end = (count == UINT32_MAX || count > num - first_slot) ? num : first_slot + count;

    first_word = first_slot >> 5;
    last_word = (end - 1) >> 5;

    if (first_word == last_word)
    {
        mask = (end - first_slot == 32) ? ~0u : (((1u << (end - first_slot)) - 1u) << (first_slot & 31u));
        return (bitmap[first_word] & mask) != 0;
    }

    mask = ~0u << (first_slot & 31u);
    if (bitmap[first_word] & mask)
        return true;

    for (i = first_word + 1; i < last_word; i++)
        if (bitmap[i])
            return true;

    mask = ~0u >> (31u - ((end - 1) & 31u));
    return (bitmap[last_word] & mask) != 0;
}

size_t vkd3d_stereo_heap_payload_half(struct d3d12_device *device, const void *payload)
{
    const uint8_t *ptr = payload;
    size_t half = 0;
    size_t i;

    if (!device->stereo.enabled)
        return 0;

    spinlock_acquire(&vkd3d_stereo_heap_registry_lock);
    for (i = 0; i < vkd3d_stereo_heap_registry_count; i++)
    {
        const struct vkd3d_stereo_heap_entry *entry = &vkd3d_stereo_heap_registry[i];
        /* Only the first image is registered, so a pointer that already sits in a shadow
         * half (never handed out as a CPU handle) does not match. */
        if (ptr >= entry->base && ptr < entry->base + entry->half)
        {
            half = entry->half;
            break;
        }
    }
    spinlock_release(&vkd3d_stereo_heap_registry_lock);

    return half;
}

void vkd3d_stereo_heap_mirror_payload(struct d3d12_device *device, void *payload, size_t size)
{
    size_t half = vkd3d_stereo_heap_payload_half(device, payload);

    if (half)
        memcpy((uint8_t *)payload + half, payload, size);
}

void vkd3d_stereo_heap_mirror_split(struct d3d12_device *device, const struct d3d12_desc_split *d)
{
    const struct d3d12_descriptor_heap *heap = d->heap;
    uint32_t set_info_mask;

    /* stereo_half is only ever non-zero on descriptor-buffer / descriptor-heap backed heaps,
     * so this is also the "legacy sets: nothing to do" gate. */
    if (!heap->stereo_half)
        return;

    set_info_mask = d->types->set_info_mask;
    while (set_info_mask)
    {
        unsigned int set_info_index = vkd3d_bitmask_iter32(&set_info_mask);
        const struct vkd3d_bindless_set_info *set_info = &device->bindless_state.legacy.set_info[set_info_index];
        const struct d3d12_descriptor_heap_set *set = &heap->sets[set_info->set_index];
        uint8_t *payload;

        if (!set->mapped_set)
            continue;

        payload = (uint8_t *)set->mapped_set + (size_t)d->offset * set->stride;
        memcpy(payload + heap->stereo_half, payload, set->stride);
    }
}

void vkd3d_stereo_heap_mirror_copy_embedded(struct d3d12_device *device,
        vkd3d_cpu_descriptor_va_t dst_va, vkd3d_cpu_descriptor_va_t src_va, size_t size)
{
    struct d3d12_desc_split_embedded dst, src;
    size_t dst_half, src_half;

    if (!device->stereo.enabled)
        return;

    dst = d3d12_desc_decode_embedded_resource_va(dst_va);
    if (!(dst_half = vkd3d_stereo_heap_payload_half(device, dst.payload)))
        return;

    /* A source without a shadow (registry full, or a heap created before stereo was
     * enabled) degrades to mono: eye 1 gets the eye-0 descriptor. */
    src = d3d12_desc_decode_embedded_resource_va(src_va);
    src_half = vkd3d_stereo_heap_payload_half(device, src.payload);

    memcpy(dst.payload + dst_half, src.payload + src_half, size);
}

VkImage vkd3d_stereo_resource_twin_image(struct d3d12_device *device, const struct d3d12_resource *resource)
{
    if (!device->stereo.enabled || !resource)
        return VK_NULL_HANDLE;
    /* T1 contract (libs/vkd3d/stereo.h): d3d12_resource_is_stereo() tests VKD3D_RESOURCE_STEREO,
     * resource->stereo_twin.image is the eye-1 VkImage allocated beside the resource. */
    if (!d3d12_resource_is_stereo(resource))
        return VK_NULL_HANDLE;
    return resource->stereo_twin.image;
}

struct vkd3d_view *vkd3d_stereo_view_get_twin(struct d3d12_device *device,
        struct d3d12_resource *resource, struct vkd3d_view *view, const struct vkd3d_view_key *key)
{
    struct vkd3d_view_key twin_key;
    struct vkd3d_view *twin;
    VkImage twin_image;

    if (!view || !resource)
        return NULL;

    /* Already attached by an earlier descriptor write on the same cached view. */
    if (view->stereo_twin)
        return view->stereo_twin;

    if (key->view_type != VKD3D_VIEW_TYPE_IMAGE)
        return NULL;

    if (!(twin_image = vkd3d_stereo_resource_twin_image(device, resource)))
        return NULL;
    if (twin_image == key->u.texture.image)
        return NULL;

    /* The twin is just another cached view on the same resource, keyed by the twin VkImage
     * (vkd3d_view_entry_hash hashes u.texture.image). The resource's view map owns both,
     * so the pointer below needs no reference of its own and dies with the map. */
    twin_key = *key;
    twin_key.u.texture.image = twin_image;
    if (!(twin = vkd3d_view_map_create_view(&resource->view_map, device, &twin_key)))
    {
        WARN("stereo: failed to create twin view for resource %p.\n", resource);
        return NULL;
    }

    /* Benign race: two threads can only ever store the same cached pointer. */
    view->stereo_twin = twin;
    return twin;
}
