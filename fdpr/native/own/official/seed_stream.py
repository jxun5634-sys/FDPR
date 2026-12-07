"""Collision-free, reproducible namespaces for Python random.Random seeds.

The root is the paired repetition seed; mode/case/worker count is deliberately
excluded so A0/A1/A2/A3 share the same indexed initial streams.
"""
SEED_POLICY = 'fdpr_root64_domain8_index56_v2'

def stream_seed(root_seed, index=0, domain=0):
    if not isinstance(root_seed, int) or not 0 <= root_seed < 2**64:
        raise ValueError('root seed must be an unsigned 64-bit integer')
    if not isinstance(index, int) or not 0 <= index < 2**56:
        raise ValueError('stream index exceeds its namespace')
    if not isinstance(domain, int) or not 0 <= domain < 256:
        raise ValueError('domain exceeds its namespace')
    # Python Random consumes all integer seed bits; never truncate to uint32.
    return (root_seed << 64) | (domain << 56) | index
