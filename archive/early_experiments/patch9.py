# Patch 9: hash index for the transform allocation list (was a linear scan per deferred allocation -> O(n^2)).
import sys
d = sys.argv[1]
def load(p):
    s = open(p, newline='').read(); return s.replace('\r\n', '\n'), '\r\n' in s
def save(p, s, crlf): open(p, 'w', newline='').write(s.replace('\n', '\r\n') if crlf else s)
def rep(s, old, new):
    assert s.count(old) == 1, old[:60]; return s.replace(old, new)

p = d + '/marshal_transform_internal.h'; s, c = load(p)
s = rep(s, "}MarshalTransformAllocation;\n", """}MarshalTransformAllocation;

/* PATCH 9: the allocation count passed around as "uint *allocation_list_length" is the first member of this
   struct, so marshal_transform_allocate_defer can reach a hash index over the list without changing signatures. */
typedef struct{
	uint count;
	uint hash_size; /* power of two, 0 = no index yet */
	uint *hash; /* entry index + 1, 0 = empty */
}MarshalTransformAllocationIndex;
#define MARSHAL_TRANSFORM_HASH_MIN_COUNT 32
""")
save(p, s, c)

p = d + '/marshal_transform_allocation.c'; s, c = load(p)
s = rep(s, '#include "marshal_transform_internal.h"\n', '''#include "marshal_transform_internal.h"

/* PATCH 9 */
static uint marshal_transform_allocation_hash(uint8 *pointer, uint32 identifyer)
{
	uint64 key = (uint64)(size_t)pointer ^ ((uint64)identifyer * 0x9E3779B97F4A7C15ull);
	key ^= key >> 33; key *= 0xFF51AFD7ED558CCDull; key ^= key >> 33;
	return (uint)key;
}

static boolean marshal_transform_allocation_index_rebuild(MarshalTransformAllocationIndex *index, MarshalTransformAllocation *list, uint count)
{
	uint i, j, size = 64, *hash;
	while(size < count * 2 + 2)
		size <<= 1;
	hash = calloc(size, sizeof *hash);
	if(hash == NULL)
		return FALSE;
	for(i = 0; i < count; i++)
	{
		for(j = marshal_transform_allocation_hash(list[i].pointer_from, list[i].identifyer) & (size - 1); hash[j] != 0; j = (j + 1) & (size - 1))
			if(list[hash[j] - 1].pointer_from == list[i].pointer_from && list[hash[j] - 1].identifyer == list[i].identifyer)
				break; /* keep the first (oldest) entry, as the linear scan did */
		if(hash[j] == 0)
			hash[j] = i + 1;
	}
	free(index->hash);
	index->hash = hash;
	index->hash_size = size;
	return TRUE;
}
''')
old_scan = s[s.index('\tcount = *allocation_list_length;\n\ta = *allocation_list;\n\tfor(i = 0; i < count; i++)'):s.index('\tlimit = 1024;')]
s = s.replace(old_scan, '''	count = *allocation_list_length;
	a = *allocation_list;
	index = (MarshalTransformAllocationIndex *)allocation_list_length; /* PATCH 9 */
	if(index->hash_size == 0 && count >= MARSHAL_TRANSFORM_HASH_MIN_COUNT)
		marshal_transform_allocation_index_rebuild(index, a, count);
	if(index->hash_size != 0)
	{
		for(slot = marshal_transform_allocation_hash(input_pointer, identifyer) & (index->hash_size - 1); index->hash[slot] != 0; slot = (slot + 1) & (index->hash_size - 1))
		{
			a = &(*allocation_list)[index->hash[slot] - 1];
			if(a->pointer_from == input_pointer && a->identifyer == identifyer)
			{
				*output_pointer = a->pointer_to;
				if(allocation_id != NULL)
					*allocation_id = a->allocation_id;
				return FALSE;
			}
		}
	}else
	{
		for(i = 0; i < count; i++)
		{
			if(0 == memcmp(&input_pointer, &a->pointer_from, sizeof(void *)))
			{
				if(a->identifyer == identifyer)
				{
					*output_pointer = a->pointer_to;
					if(allocation_id != NULL)
						*allocation_id = a->allocation_id;
					return FALSE;
				}
			}
			a++;
		}
	}
''')
s = rep(s, '\tuint i, count, limit;\n', '\tuint i, count, limit, slot = 0;\n\tMarshalTransformAllocationIndex *index;\n')
s = rep(s, '\t(*allocation_list_length) = count + 1;\n\treturn TRUE;', '''	(*allocation_list_length) = count + 1;
	if(index->hash_size != 0) /* PATCH 9: slot is the empty slot found by the lookup above */
	{
		if((count + 1) * 2 > index->hash_size)
			marshal_transform_allocation_index_rebuild(index, *allocation_list, count + 1);
		else
			index->hash[slot] = count + 1;
	}
	return TRUE;''')
if '#include <stdlib.h>' not in s: s = '#include <stdlib.h>\n' + s
save(p, s, c)

p = d + '/marshal_transform_execute.c'; s, c = load(p)
s = rep(s, '\tuint i, alloctaion_count = 1;\n', '\tuint i;\n\tMarshalTransformAllocationIndex index = {1, 0, NULL}; /* PATCH 9 */\n#define alloctaion_count index.count\n')
s = rep(s, '\tif(a != allocation_buffers)\n\t\tfree(a);\n\treturn i == alloctaion_count;\n}', '\tif(a != allocation_buffers)\n\t\tfree(a);\n\tfree(index.hash);\n\treturn i == alloctaion_count;\n#undef alloctaion_count\n}')
save(p, s, c)
print('ok')
