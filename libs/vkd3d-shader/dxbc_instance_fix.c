/*
 * Copyright 2026 DisplayXR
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

/*
 * Rewrite of one faulty load in Unreal Engine 4 instanced static mesh vertex shaders compiled with
 * instanced stereo (seen on UE 4.25).
 *
 * With instanced stereo every object is drawn as two instances, one per eye, and the shader indexes
 * its per-instance buffers with (SV_InstanceID >> 1) + InstanceOffset:
 *
 *     ushr rA.c, vI.x, l(1)
 *     movc rA.c, rF.f, rA.c, vI.x          ; rF.f = "instanced stereo is on"
 *     iadd rA.c, rA.c, cbN[k].x
 *
 * The per-instance lightmap scale and bias are loaded with the raw id instead:
 *
 *     iadd rD.d, vI.x, cbN[k].x
 *     ld   ..., rD.dddd, tM
 *
 * so eye 1 reads another object's entry, or past the end of the buffer (zero): the lightmap
 * coordinate is (0, 0) and the baked ambient light is lost. The faulty iadd is replaced by
 *
 *     ilt  rD.d, l(0), <flag>              ; <flag> = the operand the shader itself tests
 *     and  rD.d, rD.d, l(1)
 *     ushr rD.d, vI.x, rD.d
 *     iadd rD.d, rD.d, cbN[k].x
 *
 * The shader is only touched when the first pattern is found, which makes the match self-checking.
 */
#define VKD3D_DBG_CHANNEL VKD3D_DBG_CHANNEL_SHADER

#include "vkd3d_shader_private.h"

#define OP_AND 1u
#define OP_IADD 30u
#define OP_ILT 34u
#define OP_CUSTOMDATA 53u
#define OP_MOVC 55u
#define OP_USHR 85u

#define OPERAND_TEMP 0u
#define OPERAND_INPUT 1u
#define OPERAND_IMM32 4u
#define OPERAND_CB 8u

#define TAG(a, b, c, d) ((uint32_t)(a) | ((uint32_t)(b) << 8) | ((uint32_t)(c) << 16) | ((uint32_t)(d) << 24))

struct operand
{
    const uint32_t *tok; /* first token */
    unsigned int len;    /* tokens, immediates and indices included */
    unsigned int type;
    bool simple;         /* no extended token, immediate indices only */
};

static bool read_operand(const uint32_t *p, const uint32_t *end, struct operand *o)
{
    uint32_t t, dim, i, rep;
    unsigned int len = 1;
    if (p >= end)
        return false;
    t = p[0];
    o->tok = p;
    o->type = (t >> 12) & 0xff;
    o->simple = true;
    if (t & 0x80000000u)
    {
        o->simple = false;
        while (p + len < end && (p[len] & 0x80000000u))
            len++;
        len++;
    }
    if (o->type == OPERAND_IMM32)
    {
        uint32_t n = t & 3;
        len += n == 1 ? 1 : n == 2 ? 4 : 0;
    }
    else if (o->type == 5 /* immediate64 */)
    {
        uint32_t n = t & 3;
        len += n == 1 ? 2 : n == 2 ? 8 : 0;
    }
    dim = (t >> 20) & 3;
    for (i = 0; i < dim; i++)
    {
        rep = (t >> (22 + 3 * i)) & 7;
        if (rep == 0)
            len += 1;
        else if (rep == 1)
            len += 2;
        else
        {
            /* Relative forms: an optional immediate, then a nested operand. */
            struct operand rel;
            o->simple = false;
            if (rep == 3)
                len += 1;
            else if (rep == 4)
                len += 2;
            if (!read_operand(p + len, end, &rel))
                return false;
            len += rel.len;
        }
    }
    if (p + len > end)
        return false;
    o->len = len;
    return true;
}

static bool operand_equal(const struct operand *a, const struct operand *b)
{
    return a->len == b->len && !memcmp(a->tok, b->tok, a->len * sizeof(uint32_t));
}

/* A one-component write mask of a temp, e.g. r5.w: returns the component, or -1. */
static int dst_temp_component(const struct operand *o)
{
    uint32_t t = o->tok[0], mask;
    if (!o->simple || o->type != OPERAND_TEMP || o->len != 2 || (t & 3) != 2 || ((t >> 2) & 3) != 0)
        return -1;
    mask = (t >> 4) & 0xf;
    switch (mask)
    {
        case 1: return 0;
        case 2: return 1;
        case 4: return 2;
        case 8: return 3;
        default: return -1;
    }
}

/* The source token that reads one component of the same register. */
static uint32_t src_select1(uint32_t dst_token, int component)
{
    return (dst_token & ~0xfffu) | 2u | (2u << 2) | ((uint32_t)component << 4);
}

/* Is the source operand "one component of the temp that dst names"? */
static bool src_is_component_of(const struct operand *src, const struct operand *dst, int component)
{
    uint32_t t = src->tok[0];
    if (!src->simple || src->type != OPERAND_TEMP || src->len != 2 || src->tok[1] != dst->tok[1])
        return false;
    if ((t & 3) != 2)
        return false;
    if (((t >> 2) & 3) == 2) /* select 1 */
        return (int)((t >> 4) & 3) == component;
    if (((t >> 2) & 3) == 1) /* swizzle: the first component is what a scalar instruction reads */
        return (int)((t >> 4) & 3) == component;
    return false;
}

struct insn
{
    const uint32_t *p;
    unsigned int len;
    unsigned int op;
    unsigned int n;
    struct operand o[4];
};

static bool read_insn(const uint32_t *p, const uint32_t *end, struct insn *in, unsigned int want_operands)
{
    const uint32_t *q;
    unsigned int i;
    in->p = p;
    in->op = p[0] & 0x7ff;
    in->n = 0;
    if (in->op == OP_CUSTOMDATA)
    {
        if (p + 1 >= end)
            return false;
        in->len = p[1];
        return in->len >= 2 && p + in->len <= end;
    }
    in->len = (p[0] >> 24) & 0x7f;
    if (!in->len || p + in->len > end)
        return false;
    if (!want_operands)
        return true;
    q = p + 1;
    if (p[0] & 0x80000000u)
    {
        while (q < p + in->len && (q[0] & 0x80000000u))
            q++;
        q++;
    }
    for (i = 0; i < want_operands; i++)
    {
        if (q >= p + in->len || !read_operand(q, p + in->len, &in->o[i]))
            return true; /* fewer operands than asked: n says how many */
        q += in->o[i].len;
        in->n++;
    }
    if (q != p + in->len)
        in->n = 0; /* more operands than this instruction form has: not the shape looked for */
    return true;
}

/* Returns 1 and a new blob (vkd3d_free() it) when the shader was rewritten, 0 when it does not have the
 * fault, a negative value when the blob could not be read. patched_count: rewritten loads. */
int vkd3d_shader_fix_instanced_stereo_instance_index(const void *code, size_t size,
        void **out_code, size_t *out_size, unsigned int *patched_count)
{
    const uint8_t *b = code;
    const uint32_t *hdr, *chunk = NULL, *tokens, *end, *p;
    uint32_t chunk_count, i, total, shex_index = 0, shex_size = 0, shex_offset = 0;
    struct insn in, prev = {0}, prev2 = {0};
    struct operand inst_id = {0}, inst_off = {0}, flag = {0};
    bool have_good = false;
    const uint32_t *bad[16];
    unsigned int bad_count = 0, k, grow;
    uint32_t *nb, *w;
    uint8_t *out;
    const uint32_t *src;

    *out_code = NULL;
    *out_size = 0;
    if (patched_count)
        *patched_count = 0;
    if (size < 32 || (size & 3) || memcmp(b, "DXBC", 4))
        return -1;
    hdr = (const uint32_t *)b;
    total = hdr[6];
    chunk_count = hdr[7];
    if (total != size || chunk_count > 64 || 32 + (size_t)chunk_count * 4 > size)
        return -1;
    for (i = 0; i < chunk_count; i++)
    {
        uint32_t off = hdr[8 + i];
        const uint32_t *c;
        if (off > size - 8 || (off & 3))
            return -1;
        c = (const uint32_t *)(b + off);
        if (c[1] > size - 8 - off)
            return -1;
        if (c[0] == TAG('S', 'H', 'E', 'X') || c[0] == TAG('S', 'H', 'D', 'R'))
        {
            chunk = c;
            shex_index = i;
            shex_size = c[1];
            shex_offset = off;
        }
    }
    if (!chunk || shex_size < 8 || (shex_size & 3))
        return 0;
    tokens = chunk + 2;
    /* Vertex shaders only: program type in bits 16..31 of the version token, 1 = vertex. */
    if ((tokens[0] >> 16) != 1)
        return 0;
    if (tokens[1] * 4 > shex_size || tokens[1] < 2)
        return -1;
    end = tokens + tokens[1];

    /* Pass 1: the good pattern, which names the instance id input, the offset and the flag. */
    for (p = tokens + 2; p < end; p += in.len)
    {
        if (!read_insn(p, end, &in, 0))
            return -1;
        if (in.op == OP_IADD || in.op == OP_USHR || in.op == OP_MOVC || in.op == OP_ILT)
        {
            if (!read_insn(p, end, &in, in.op == OP_MOVC ? 4 : 3))
                return -1;
        }
        if (!have_good && in.op == OP_IADD && in.n == 3 && prev.op == OP_MOVC && prev.n == 4 &&
                prev2.op == OP_USHR && prev2.n == 3)
        {
            int c = dst_temp_component(&prev2.o[0]);
            const struct operand *id = &prev2.o[1], *one = &prev2.o[2];
            if (c >= 0 && id->simple && id->type == OPERAND_INPUT && id->len == 2 &&
                    one->type == OPERAND_IMM32 && one->len == 2 && one->tok[1] == 1 &&
                    operand_equal(&prev.o[0], &prev2.o[0]) && src_is_component_of(&prev.o[2], &prev2.o[0], c) &&
                    operand_equal(&prev.o[3], id) &&
                    operand_equal(&in.o[0], &prev2.o[0]) && src_is_component_of(&in.o[1], &prev2.o[0], c) &&
                    in.o[2].simple && in.o[2].type == OPERAND_CB && in.o[2].len == 3 &&
                    prev.o[1].simple && prev.o[1].type == OPERAND_TEMP && prev.o[1].len == 2)
            {
                inst_id = *id;
                inst_off = in.o[2];
                /* The flag: the nearest earlier "ilt rF.f, l(0), cb[..]" that writes the register
                 * the movc tests. */
                {
                    const uint32_t *q;
                    struct insn f;
                    for (q = tokens + 2; q < prev2.p; q += f.len)
                    {
                        if (!read_insn(q, end, &f, 0))
                            return -1;
                        if (f.op != OP_ILT)
                            continue;
                        if (!read_insn(q, end, &f, 3))
                            return -1;
                        if (f.n == 3 && dst_temp_component(&f.o[0]) >= 0 &&
                                src_is_component_of(&prev.o[1], &f.o[0], dst_temp_component(&f.o[0])) &&
                                f.o[1].type == OPERAND_IMM32 && f.o[1].len == 2 && f.o[1].tok[1] == 0 &&
                                f.o[2].simple && f.o[2].type == OPERAND_CB && f.o[2].len == 3)
                            flag = f.o[2];
                    }
                }
                if (flag.tok)
                    have_good = true;
            }
        }
        prev2 = prev;
        prev = in;
    }
    if (!have_good)
        return 0;

    /* Pass 2: every "iadd rD.d, vI.x, cbN[k].x" with the raw id. */
    for (p = tokens + 2; p < end; p += in.len)
    {
        if (!read_insn(p, end, &in, 0))
            return -1;
        if (in.op != OP_IADD)
            continue;
        if (!read_insn(p, end, &in, 3))
            return -1;
        if (in.n == 3 && dst_temp_component(&in.o[0]) >= 0 && operand_equal(&in.o[1], &inst_id) &&
                operand_equal(&in.o[2], &inst_off) && in.len == 8)
        {
            if (bad_count == 16)
                return 0;
            bad[bad_count++] = p;
        }
    }
    if (!bad_count)
        return 0;

    grow = bad_count * (8 + 7 + 7 + 8 - 8); /* tokens */
    *out_size = size + grow * 4;
    if (!(out = vkd3d_malloc(*out_size)))
        return -1;
    /* Everything before the shader tokens. */
    memcpy(out, b, shex_offset + 8);
    nb = (uint32_t *)(out + shex_offset + 8);
    w = nb;
    src = tokens;
    for (k = 0; k < bad_count; k++)
    {
        const uint32_t *t = bad[k];
        uint32_t d0 = t[1], d1 = t[2];
        int c = (d0 >> 4) & 0xf;
        uint32_t s;
        c = c == 1 ? 0 : c == 2 ? 1 : c == 4 ? 2 : 3;
        s = src_select1(d0, c);
        memcpy(w, src, (size_t)(t - src) * 4);
        w += t - src;
        /* ilt rD.d, l(0), flag */
        *w++ = OP_ILT | (8u << 24);
        *w++ = d0; *w++ = d1;
        *w++ = 0x00004001u; *w++ = 0;
        memcpy(w, flag.tok, 12); w += 3;
        /* and rD.d, rD.d, l(1) */
        *w++ = OP_AND | (7u << 24);
        *w++ = d0; *w++ = d1;
        *w++ = s; *w++ = d1;
        *w++ = 0x00004001u; *w++ = 1;
        /* ushr rD.d, vI.x, rD.d */
        *w++ = OP_USHR | (7u << 24);
        *w++ = d0; *w++ = d1;
        *w++ = inst_id.tok[0]; *w++ = inst_id.tok[1];
        *w++ = s; *w++ = d1;
        /* iadd rD.d, rD.d, cbN[k].x */
        *w++ = OP_IADD | (8u << 24);
        *w++ = d0; *w++ = d1;
        *w++ = s; *w++ = d1;
        memcpy(w, inst_off.tok, 12); w += 3;
        src = t + 8;
    }
    memcpy(w, src, (size_t)(end - src) * 4);
    w += end - src;
    /* Whatever follows the token stream inside the chunk, then the later chunks. */
    {
        const uint8_t *rest = (const uint8_t *)end;
        size_t rest_size = size - (size_t)(rest - b);
        memcpy(w, rest, rest_size);
    }
    nb[1] = tokens[1] + grow;
    ((uint32_t *)(out + shex_offset))[1] = shex_size + grow * 4;
    {
        uint32_t *oh = (uint32_t *)out;
        oh[6] = (uint32_t)*out_size;
        for (i = 0; i < chunk_count; i++)
            if (hdr[8 + i] > shex_offset)
                oh[8 + i] = hdr[8 + i] + grow * 4;
        (void)shex_index;
        vkd3d_compute_dxbc_checksum(out, *out_size, &oh[1]);
    }
    *out_code = out;
    if (patched_count)
        *patched_count = bad_count;
    return 1;
}
