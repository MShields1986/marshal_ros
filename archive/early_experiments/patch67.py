# Patches 6 and 7. usage: python3 -I patch67.py <marshal_patched dir>
import sys, re
d = sys.argv[1]
def load(p):
    s = open(p, newline='').read(); crlf = '\r\n' in s
    return s.replace('\r\n', '\n'), crlf
def save(p, s, crlf):
    open(p, 'w', newline='').write(s.replace('\n', '\r\n') if crlf else s)

# --- marshal_transform_allocation.c ---
p = d + '/marshal_transform_allocation.c'; s, crlf = load(p)
old7 = """		if(count == 1024)
		{
			al = malloc((sizeof * *allocation_list) * (count << 2));
			memcpy(*allocation_list, a, (sizeof *a) * 1024);
		}else
			al = realloc(*allocation_list, (sizeof * *allocation_list) * (count << 2));
		if(al == NULL)
		{
			*output_pointer = NULL;
			*allocation_id = 0;
			return FALSE;
		}
		if(count == 1024)
			memcpy(al, allocation_list, (sizeof *al) * 1024);
		*allocation_list = al;"""
new7 = """		if(count == 1024) /* PATCH 7: the first growth moves the list off the caller's stack buffer; the old code copied in the wrong direction and from the wrong pointer */
		{
			al = malloc((sizeof * *allocation_list) * (count << 2));
			if(al != NULL)
				memcpy(al, *allocation_list, (sizeof *al) * 1024);
		}else
			al = realloc(*allocation_list, (sizeof * *allocation_list) * (count << 2));
		if(al == NULL)
		{
			*output_pointer = NULL;
			*allocation_id = 0;
			return FALSE;
		}
		*allocation_list = al;"""
assert s.count(old7) == 1; s = s.replace(old7, new7)
old6 = """		if(a->pointer_to != NULL)
			memset(a->pointer_to, 0, elements * size_of);"""
new6 = """		/* PATCH 6: struct allocations are already zeroed by marshal_allocation_allocate_raw (patch 5) and number
		   allocations are fully written by the following conversion, which zeroes any unwritten tail
		   (MARSHAL_ZERO_TAIL). Skipping the memset avoids a full extra pass over large arrays. */
		if(a->pointer_to != NULL && !MARSHAL_TYPE_IS_STRUCT(type) && !(type < MARSHAL_TYPE_END_OF_NUMBERS))
			memset(a->pointer_to, 0, elements * size_of);"""
assert s.count(old6) == 1; s = s.replace(old6, new6)
save(p, s, crlf)

# --- marshal_transform_execute.c: zero unwritten tails after to-Marshal number conversions ---
p = d + '/marshal_transform_execute.c'; s, crlf = load(p)
macro = """/* PATCH 6: zero the part of a deferred number allocation that a conversion did not write */
#define MARSHAL_ZERO_TAIL(code) do { if(write_indirected != write && alloc_size > size) memset(&write_indirected[size << marshal_type_shift[((code) >> 4) & 0xF]], 0, (alloc_size - size) << marshal_type_shift[((code) >> 4) & 0xF]); } while(0)
"""
anchor = '#include "marshal_transform_internal.h"\n'
assert s.count(anchor) == 1; s = s.replace(anchor, anchor + macro)
cases = {
 'MARSHAL_OP_CONVERT_NUMBER_MARSHAL_TO_MARSHAL:': ('marshal_generated_conversion_read_write(read_indirected, write_indirected, (uint8)(from_type | (to_type << 4)), size);', '(uint8)(from_type | (to_type << 4))'),
 'MARSHAL_OP_CONVERT_NUMBER_MEMORY_TO_MARSHAL:': ('marshal_generated_conversion_write(read_indirected, write_indirected, (uint8)(from_type | (to_type << 4)), size);', '(uint8)(from_type | (to_type << 4))'),
 'MARSHAL_OP_CONVERT_NUMBER_WITH_PARAM_MARSHAL_TO_MARSHAL:': ('marshal_generated_conversion_read_write(read_indirected, write_indirected, conversion, size);', 'conversion'),
 'MARSHAL_OP_CONVERT_NUMBER_WITH_PARAM_MEMORY_TO_MARSHAL:': ('marshal_generated_conversion_write(read_indirected, write_indirected, conversion, size);', 'conversion'),
 'MARSHAL_OP_CONVERT_EXPRESSION_INTEGER_MARSHAL_TO_MARSHAL :': (None, 'conversion'),
 'MARSHAL_OP_CONVERT_EXPRESSION_INTEGER_MEMORY_TO_MARSHAL :': (None, 'conversion'),
 'MARSHAL_OP_CONVERT_EXPRESSION_DOUBLE_MARSHAL_TO_MARSHAL:': (None, 'conversion'),
 'MARSHAL_OP_CONVERT_EXPRESSION_DOUBLE_MEMORY_TO_MARSHAL:': (None, 'conversion'),
}
for label, (call, code) in cases.items():
    i = s.index('case ' + label)
    j = s.index('break;', i)
    block = s[i:j]
    if call is None:
        # expression ops: the conversion call ends with '...);' inside 'if(read_indirected != NULL)\n{ ... }'
        m = re.search(r'(marshal_generated_conversion_\w+\(read_indirected, write_indirected, conversion, size[^;]*\);)', block, re.S)
        assert m, label
        call = m.group(1)
    assert block.count(call) == 1, (label, block.count(call))
    block = block.replace(call, call + '\n\t\t\t\t\t\tMARSHAL_ZERO_TAIL(' + code + ');')
    s = s[:i] + block + s[j:]
    print('patched', label)
save(p, s, crlf)
