# Rebuild patches P1..P10 + in-buffer API as individual commits in the marshal repo.
# usage: python3 -I make_patch_series.py <repo> <final_patched_dir> <tests_dir>
import sys, os, ast, shutil, subprocess, tempfile
R, F, T = sys.argv[1:4]
TRAILER = "\n\nCo-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>\nClaude-Session: https://claude.ai/code/session_01KYvZuTCttjaf1UC5SpvkzY\n"

def rd(p): return open(p, newline='').read()
def wr(p, s): open(p, 'w', newline='').write(s)
def replace_crlf(path, old, new):
    s = rd(path); crlf = '\r\n' in s; s = s.replace('\r\n', '\n')
    old = old.replace('\r\n', '\n'); new = new.replace('\r\n', '\n')
    assert s.count(old) == 1, (path, old[:60]); s = s.replace(old, new)
    wr(path, s.replace('\n', '\r\n') if crlf else s)
def snippet(name, f):
    replace_crlf(os.path.join(R, f), rd(f'{T}/patches/{name}.old'), rd(f'{T}/patches/{name}.new'))
def final(*files):
    for f in files: shutil.copyfile(os.path.join(F, f), os.path.join(R, f))
def commit(title, body):
    subprocess.run(['git', '-C', R, 'add', '-A'], check=True)
    subprocess.run(['git', '-C', R, 'commit', '-q', '-m', title + '\n\n' + body.strip() + TRAILER], check=True)
    print('committed:', title)
def strings_from(script):
    out = {}
    for node in ast.parse(rd(script)).body:
        if isinstance(node, ast.Assign) and isinstance(node.value, ast.Constant) and isinstance(node.value.value, str):
            out[node.targets[0].id] = node.value.value
    return out

snippet('p1', 'marshal_parser.c')
commit('Fix uninitialised member "completed" flag in parser (P1)', '''
The ';' handler initialises a new struct member without setting
m->completed. MSVC debug builds fill the stack with 0xCC so it happened to
be non-zero; with GCC/Clang every schema failed with "Structure with no
members".''')
final('marshal_pack_struct.c')
commit('Fix out-of-bounds read of marshal_type_shift for custom types (P2)', '''
marshal_type_shift has 64 entries but was indexed with custom (struct /
enum) type ids. Found by AddressSanitizer.''')
final('marshal_parser.c')
commit('Fix C layout of nested by-value structs (P3)', '''
marshal_parser_structure_sizeof had a lookup loop whose result was never
stored, so nested by-value structs got size/alignment 0 and every
following member of the memory layout had the wrong offset. Store the
computed size and alignment on the matching type.''')
final('marshal_handle.c')
commit('Fix "1 < 31" typo in marshal_handle_free (P4)', '''
The pool flag test used a comparison instead of a shift.''')
snippet('p5', 'marshal_api_allocation.c')
commit('Zero struct allocations in marshal_allocation_allocate_raw (P5)', '''
Transforms never write the length members of Marshal structs (for
"char *[len]x" the len member), so serialized messages contained stale
heap bytes, which is an information leak when messages are sent to other
processes. Struct allocations are now zero filled.''')
s7 = strings_from(f'{T}/patch67.py')
replace_crlf(os.path.join(R, 'marshal_transform_allocation.c'), s7['old7'], s7['new7'])
commit('Fix stack buffer overflow with more than 1024 deferred allocations (P7)', '''
When the transform allocation list outgrows its 1024 entry stack buffer
the old code copied in the wrong direction and from the wrong pointer.
Any message with more than 1024 strings / nested arrays corrupted the
stack (confirmed with AddressSanitizer).''')
# P6: execute.c part comes from running patch67.py on pristine copies
with tempfile.TemporaryDirectory() as tmp:
    for f in ('marshal_transform_allocation.c', 'marshal_transform_execute.c'):
        subprocess.run(['git', '-C', R, 'show', f'upstream:{f}'], stdout=open(os.path.join(tmp, f), 'wb'), check=True)
    subprocess.run([sys.executable, '-I', f'{T}/patch67.py', tmp], check=True, stdout=subprocess.DEVNULL)
    shutil.copyfile(os.path.join(tmp, 'marshal_transform_execute.c'), os.path.join(R, 'marshal_transform_execute.c'))
replace_crlf(os.path.join(R, 'marshal_transform_allocation.c'), s7['old6'], s7['new6'])
commit('Do not zero number arrays before converting into them (P6)', '''
marshal_transform_allocate_defer memset every deferred allocation and the
following conversion then overwrote it, an extra full pass over large
payloads (~330 us for a 6 MB image). Number allocations are no longer
cleared up front; the conversion ops zero only a tail they do not write.''')
snippet('p8a', 'marshal_internal.h')
final('marshal_generated_convert2.c')
commit('Use native conversions on little-endian targets (P8)', '''
Without MARSHAL_LITTLE_ENDIAN the portable byte-by-byte conversions are
used even for same-type float/double arrays (2x a memcpy). Enable the
native mapping when the compiler reports a little-endian target. Defining
MARSHAL_LITTLE_ENDIAN directly does not compile (marshal_pack_struct.c).
Serialized bytes are unchanged.''')
subprocess.run([sys.executable, '-I', f'{T}/patch9.py', R], check=True, stdout=subprocess.DEVNULL)
commit('Hash index for the transform allocation list (P9)', '''
Each deferred allocation searched the whole list linearly, so building a
message with n strings / nested arrays was O(n^2): 662 ms for 64k items.
A hash index is built once the list has 32 entries: 4 ms for 64k items.''')
final('marshal_internal.h', 'marshal_api_allocation.c')
commit('Optional alignment of large allocation contents (P10)', '''
New handle flag MARSHAL_HF_ALIGN_ALLOCATIONS: number and struct
allocations of at least MARSHAL_ALLOCATION_ALIGN_MIN_SIZE (256) bytes get
their content placed at a MARSHAL_ALLOCATION_ALIGNMENT (64) aligned
address, preceded by an unreferenced uint8 pad allocation. Off by
default; used by in-buffer handles.''')
final('marshal_inbuffer.c', 'marshal_inbuffer.h')
commit('Add in-buffer handles for building messages in place', '''
marshal_handle_create_in_buffer builds a message directly in a caller
provided buffer (e.g. a shared memory chunk): the schema is copied once,
allocations are appended in place, the payload is copied exactly once
and large arrays are 64-byte aligned. Also enables zero-copy "loaned"
publishing via marshal_allocation_allocate_raw + marshal_pointer_root_set.''')
r = subprocess.run(['diff', '-r', '-x', '.git', '-x', '*.o', F, R], capture_output=True, text=True)
print('final tree identical to', F, ':', r.returncode == 0); print(r.stdout[:2000])
