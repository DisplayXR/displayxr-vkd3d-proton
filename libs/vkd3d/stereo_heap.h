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

#ifndef __VKD3D_STEREO_HEAP_H
#define __VKD3D_STEREO_HEAP_H

#include "vkd3d_private.h"

/* M4 stereo (T2): twin views and the shadow half of CBV_SRV_UAV descriptor heaps.
 *
 * Every CBV_SRV_UAV descriptor heap (shader-visible and staging) is laid out twice
 * in its host/device allocation while device->stereo.enabled. The first image holds
 * eye 0, the second image, heap->stereo_half bytes further, holds eye 1. A descriptor
 * write stores eye 0 at its normal payload address and eye 1 at payload + stereo_half:
 * the twin view when the resource is stereo (d3d12_resource_is_stereo()), a byte copy
 * otherwise. Per-eye binding only moves the heap base by stereo_half
 * (d3d12_command_list_stereo_set_heap_eye() in command.c), so bindless indices,
 * table offsets and GPU handle arithmetic are identical in both eyes.
 *
 * Supported heap models: VK_EXT_descriptor_heap and VK_EXT_descriptor_buffer
 * (embedded or not). Legacy descriptor sets cannot be rebased, so they never get a
 * shadow half (stereo_half == 0) and every helper here is a no-op for them.
 *
 * Everything in this file is inert unless device->stereo.enabled (owned by T1). */

/* Heap registry. Embedded-mutable CPU handles are raw payload pointers with no path
 * back to the owning heap, so the shadow stride (and the owning heap + slot, for the UAV
 * bitmap below) is looked up by address range. The registry is process global: payload
 * pointers are unique across devices. register() also allocates heap->stereo_uav_bitmap;
 * call it once heap->cpu_va is final (d3d12_descriptor_heap_create), unregister() frees it. */
void vkd3d_stereo_heap_register(struct d3d12_descriptor_heap *heap);
void vkd3d_stereo_heap_unregister(struct d3d12_descriptor_heap *heap);

/* Stereo UAV bitmap, the compute replay rule. Every CBV_SRV_UAV heap with a shadow half
 * (shader-visible and staging alike) carries one bit per descriptor slot that currently
 * holds a UAV view of a stereo-twinned texture (heap->stereo_uav_bitmap) and the number of
 * set bits (heap->stereo_uav_count). A UAV write of such a texture sets the slot's bit; any
 * other write to the slot (CBV, SRV, null, buffer or mono-texture UAV) clears it; copies
 * carry the source slot's bit along. d3d12_command_list_stereo_classify_dispatch() replays a
 * dispatch per eye only when a UAV range of one of its bound descriptor tables covers a set
 * bit: buffers are never twinned, and a dispatch that merely reads stereo textures while
 * writing mono outputs must run once (an in-place simulation step would otherwise advance
 * twice per frame). */

/* Sets (stereo_uav) or clears the bit of the slot desc_va names. A no-op without stereo, for
 * a heap without a bitmap, and for a slot outside desc.NumDescriptors (meta descriptors).
 * Clearing costs one load while no slot in the process is marked, which is the common case. */
void vkd3d_stereo_heap_mark_uav(struct d3d12_device *device, vkd3d_cpu_descriptor_va_t desc_va, bool stereo_uav);

/* The destination slots take the source slots' bits (all clear when the source heap has no
 * bitmap). The VA form resolves embedded payload pointers through the registry; the split
 * form is for the non-embedded copy paths that already decoded both VAs. src_heap may be NULL. */
void vkd3d_stereo_heap_copy_uav_marks(struct d3d12_device *device,
        vkd3d_cpu_descriptor_va_t dst_va, vkd3d_cpu_descriptor_va_t src_va, unsigned int count);
void vkd3d_stereo_heap_copy_uav_marks_split(struct d3d12_device *device,
        struct d3d12_descriptor_heap *dst_heap, uint32_t dst_offset,
        const struct d3d12_descriptor_heap *src_heap, uint32_t src_offset, unsigned int count);

/* True when any slot in [first_slot, first_slot + count) is marked. count == UINT32_MAX (an
 * unbounded descriptor range) runs to the end of the heap; the range is clamped to
 * desc.NumDescriptors. One compare when the heap has no marks, a word scan otherwise. */
bool vkd3d_stereo_heap_uav_range_has_stereo(const struct d3d12_descriptor_heap *heap,
        uint32_t first_slot, uint32_t count);

/* Returns the shadow stride in bytes for a payload pointer inside a registered heap,
 * or 0 when stereo is off / the heap has no shadow / the pointer is unknown. */
size_t vkd3d_stereo_heap_payload_half(struct d3d12_device *device, const void *payload);

/* Byte-copies [payload, payload + size) to payload + half when the heap has a shadow. */
void vkd3d_stereo_heap_mirror_payload(struct d3d12_device *device, void *payload, size_t size);

/* Non-embedded descriptor-buffer heaps: mirrors every set named in d->types->set_info_mask
 * through the heap's host mappings. No-op when d->heap->stereo_half == 0. */
void vkd3d_stereo_heap_mirror_split(struct d3d12_device *device, const struct d3d12_desc_split *d);

/* Embedded copy mirror: after d3d12_desc_copy_embedded_resource(dst, src, size) copies eye 0,
 * copies the source's eye 1 (or eye 0 again if the source heap has no shadow) into the
 * destination's shadow. */
void vkd3d_stereo_heap_mirror_copy_embedded(struct d3d12_device *device,
        vkd3d_cpu_descriptor_va_t dst_va, vkd3d_cpu_descriptor_va_t src_va, size_t size);

/* Shadow size for a CBV_SRV_UAV heap allocation of first_image_size bytes, aligned so that
 * base + half is a legal heap / descriptor buffer binding address. Returns 0 when the heap
 * gets no shadow (stereo off, unsupported model, not a CBV_SRV_UAV heap). */
VkDeviceSize vkd3d_stereo_heap_compute_half(struct d3d12_device *device,
        const D3D12_DESCRIPTOR_HEAP_DESC *desc, VkDeviceSize first_image_size);

/* True for the heap models that can rebase a heap per eye. Logs once otherwise. */
bool vkd3d_stereo_heap_model_supported(struct d3d12_device *device);

/* Twin view. view was created from key in resource->view_map; when the resource is stereo,
 * creates (or fetches) the same view on resource->stereo_twin.image in the same view map,
 * stores it in view->stereo_twin and returns it. The twin is a sibling cache entry, so it
 * lives exactly as long as view does and is never released separately. Returns NULL when
 * there is nothing to do. Safe to call with view == NULL. */
struct vkd3d_view *vkd3d_stereo_view_get_twin(struct d3d12_device *device,
        struct d3d12_resource *resource, struct vkd3d_view *view, const struct vkd3d_view_key *key);

/* VkImage of the resource's eye-1 twin, or VK_NULL_HANDLE when the resource is not stereo.
 * T1 contract: reads resource->stereo_twin.image behind d3d12_resource_is_stereo(). */
VkImage vkd3d_stereo_resource_twin_image(struct d3d12_device *device, const struct d3d12_resource *resource);

/* True when a UAV descriptor of resource must mark its slot: a texture that has a twin.
 * resource may be NULL (null UAV). */
static inline bool vkd3d_stereo_heap_uav_is_stereo(struct d3d12_device *device,
        const struct d3d12_resource *resource)
{
    return resource && d3d12_resource_is_texture(resource) &&
            vkd3d_stereo_resource_twin_image(device, resource) != VK_NULL_HANDLE;
}

#endif  /* __VKD3D_STEREO_HEAP_H */
