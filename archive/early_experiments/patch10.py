# Patch 10: optional alignment of large allocation contents (used by in-buffer handles).
import sys
d = sys.argv[1]
def load(p):
    s = open(p, newline='').read(); return s.replace('\r\n', '\n'), '\r\n' in s
def save(p, s, crlf): open(p, 'w', newline='').write(s.replace('\n', '\r\n') if crlf else s)
def rep(s, old, new):
    assert s.count(old) == 1, old[:60]; return s.replace(old, new)

p = d + '/marshal_internal.h'; s, c = load(p)
s = rep(s, "\tMARSHAL_HF_INVALID_HEADER_SIGNATURE = (1 << 7)", "\tMARSHAL_HF_ALIGN_ALLOCATIONS = (1 << 8), /* PATCH 10: pad so large allocation contents start at a MARSHAL_ALLOCATION_ALIGNMENT address (contiguous base only) */\n\tMARSHAL_HF_INVALID_HEADER_SIGNATURE = (1 << 7)")
s = rep(s, "}MarshalHandleFlags;\n", """}MarshalHandleFlags;

/* PATCH 10 */
#ifndef MARSHAL_ALLOCATION_ALIGNMENT
#define MARSHAL_ALLOCATION_ALIGNMENT 64 /* power of two */
#endif
#ifndef MARSHAL_ALLOCATION_ALIGN_MIN_SIZE
#define MARSHAL_ALLOCATION_ALIGN_MIN_SIZE 256 /* only allocations with at least this many content bytes are aligned */
#endif
""")
save(p, s, c)

p = d + '/marshal_api_allocation.c'; s, c = load(p)
s = rep(s, """	*allocation_id = h->pointer_next++;
	size = max_size = MARSHAL_PACK_ALLOCATION_PACK_SIZE_GET(content_size, dimension_fold_count);
	buffer = marshal_handle_add_to_end(h, MARSHAL_BT_ALLOCATION, size, max_size);
	if(buffer == NULL)
	{
		h->pointer_next--;""", """	/* PATCH 10: insert an unreferenced uint8 pad allocation so that the content starts aligned */
	if((h->flags & MARSHAL_HF_ALIGN_ALLOCATIONS) && content_size >= MARSHAL_ALLOCATION_ALIGN_MIN_SIZE && type != MARSHAL_TYPE_TEXT && h->sections[MARSHAL_BT_ALLOCATION].inserts == NULL)
	{
		MarshalHandleSection *section = &h->sections[MARSHAL_BT_ALLOCATION];
		size_t pad, pos = (size_t)(section->base_pointer + section->base_size) + MARSHAL_PACK_ALLOCATION_PACK_SIZE_GET(0, dimension_fold_count);
		MarshalAllocationID pad_id;
		pad = (MARSHAL_ALLOCATION_ALIGNMENT - (pos & (MARSHAL_ALLOCATION_ALIGNMENT - 1))) & (MARSHAL_ALLOCATION_ALIGNMENT - 1);
		if(pad != 0 && pad < MARSHAL_PACK_ALLOCATION_PACK_SIZE_GET(0, 0))
			pad += MARSHAL_ALLOCATION_ALIGNMENT;
		if(pad != 0 && section->base_size + pad + MARSHAL_PACK_ALLOCATION_PACK_SIZE_GET(content_size, dimension_fold_count) <= section->base_allocated)
		{
			pad_id = h->pointer_next++;
			buffer = marshal_handle_add_to_end(h, MARSHAL_BT_ALLOCATION, pad, pad);
			if(buffer == NULL)
				h->pointer_next--;
			else
				memset(marshal_pack_allocation_pack(buffer, pad - MARSHAL_PACK_ALLOCATION_PACK_SIZE_GET(0, 0), MARSHAL_TYPE_UINT8, pad_id, NULL, 0), 0, pad - MARSHAL_PACK_ALLOCATION_PACK_SIZE_GET(0, 0));
		}
	}
	*allocation_id = h->pointer_next++;
	size = max_size = MARSHAL_PACK_ALLOCATION_PACK_SIZE_GET(content_size, dimension_fold_count);
	buffer = marshal_handle_add_to_end(h, MARSHAL_BT_ALLOCATION, size, max_size);
	if(buffer == NULL)
	{
		h->pointer_next--;""")
save(p, s, c)
print('ok')
