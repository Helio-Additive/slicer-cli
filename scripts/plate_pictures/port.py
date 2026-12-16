# Helpers for the plate-picture port generators in this folder. Each
# generator is run from the repository root (python3 scripts/plate_pictures/orca.py)
# and rewrites src/plate_pictures/<engine>/ from the pinned engine source under
# references/, asserting that every line range and edit still matches; run it
# again after moving an engine pin and fix the ranges it reports. Bambu Studio's
# Camera, OpenGLManager, GLShadersManager and 3DScene_volumes copies are made by
# hand (see the line citations in each file); bambu_thumbnail_render.py makes
# its thumbnail_render.cpp.
def drop_func(s, start, note):
    """Remove the function whose definition line starts with `start` (at column 0) through its closing '}' at column 0."""
    a = s.index(start)
    assert s[a-1] == '\n', start
    lines = s[a:].split('\n')
    end = next(i for i, l in enumerate(lines) if l == '}')
    return s[:a] + '// slicer-cli: ' + note + '\n' + '\n'.join(lines[end+1:])
def sub(s, old, new, count=1):
    assert old in s, old[:120]
    return s.replace(old, new, count)
def rng(lines, a, b):
    return '\n'.join(lines[a-1:b])
