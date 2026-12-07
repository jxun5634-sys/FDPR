"""Use the frozen stage and RMP wrapper, substituting only its generator."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
original = HERE/'kernel/pure_stage.py'
source = original.read_text()
old = 'from top3_generator import build_generator'
assert source.count(old) == 1
source = source.replace(old, 'from p16_random_near2_generator import build_generator')
sys.path.insert(0, str(HERE))
exec(compile(source, str(original), 'exec'), {'__file__': str(original), '__name__': '__main__'})
