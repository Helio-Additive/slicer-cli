"""The projects of the route `parts` of benchy_fuzz.py: the settings of a job spread over the object, a modifier part,
a second part and a height range, next to paint, layer heights, pauses, copies and a second object.

A hand of that route holds three kinds of keys: `<setting>` is a setting of the project, `<scope>:<setting>` one of the
object, the part or the range the scope names, and `+<thing>` puts something into the project, its value saying
which. A setting of a scope the project does not have is left out, so that the reduction may drop either.
"""
import json, math, os, random, re, struct, zipfile
from xml.sax.saxutils import quoteattr

HEADERS = {'bambu': 'BambuStudio', 'orca': 'OrcaSlicer', 'snapmaker': 'SnapmakerOrca'}
BOX = lambda x0, x1, y0, y1, z0, z1: ([(x, y, z) for z in (z0, z1) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))],
    [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)])


def cylinder(x, y, r, z0, z1, n=24):
    ring = [(x + r * math.cos(2 * math.pi * i / n), y + r * math.sin(2 * math.pi * i / n)) for i in range(n)]
    points = [(a, b, z0) for a, b in ring] + [(a, b, z1) for a, b in ring] + [(x, y, z0), (x, y, z1)]
    return points, [t for i in range(n) for j in [(i + 1) % n] for t in ((i, j, n + j), (i, n + j, n + i), (2 * n, j, i), (2 * n + 1, n + i, n + j))]


# The Benchy's own frame: x -30..30, y -15.5..15.5, z -24..24.
BODIES = {'box': BOX(-14, 8, -20, 20, -20, 1), 'slab': BOX(-40, 40, -20, 20, -18, -12), 'column': cylinder(3, 0, 6, -30, 30),
          'inside': BOX(-12, -4, -5, 5, -21, -15), 'side': BOX(-6, 12, 2, 24, -24, 20), 'outside': BOX(33, 43, -8, 8, -24, -10)}
PARTS = {'modifier': 'modifier_part', 'second': 'normal_part', 'negative': 'negative_part', 'blocker': 'support_blocker', 'enforcer': 'support_enforcer'}
WHERE = {'bow': lambda x, y, z: x > 10, 'left': lambda x, y, z: y < 0, 'band': lambda x, y, z: -8 < z < 2, 'steps': lambda x, y, z: int(z + 24) // 3 % 2 == 0,
         'roof': lambda x, y, z: z > 10}
RANGES = {'low': (0.4, 6), 'middle': (8, 20.2), 'two': (5, 10), 'top': (30, 60)}
THINGS = {
    '+modifier': list(BODIES), '+second': ['column', 'outside', 'side'], '+negative': ['inside', 'column', 'side'], '+blocker': ['box', 'side'], '+enforcer': ['box', 'slab'],
    '+range': list(RANGES), '+paint_supports': [f'{w}:{c}' for w in WHERE for c in ('4', '8', '04083')], '+paint_seam': [f'{w}:{c}' for w in WHERE for c in ('4', '8')],
    '+paint_fuzzy_skin': [f'{w}:4' for w in WHERE], '+profile': ['fine', 'waves'], '+stop': ['pause', 'gcode', 'both'], '+ears': ['two', 'four'],
    '+copy': ['0', '30', '90'], '+turn': ['15', '45', '90'], '+scale': ['0.6', '1.1'], '+other': ['box', 'cylinder'],
    '+near': ['20', '7'],
}
PROFILES = {'fine': '0;0.2;0.2;0.2;4;0.1;14;0.12;30;0.28;48;0.2', 'waves': '0;0.2;0.2;0.2;6;0.28;12;0.1;18;0.28;24;0.1;36;0.24;48;0.16'}
STOPS = {'pause': [(10, 1, 'look')], 'gcode': [(6.2, 4, 'M117 here')], 'both': [(5, 1, ''), (12.4, 4, 'G4 P1')]}


def own_settings(engine, root, configs=('PrintObjectConfig', 'PrintRegionConfig')):
    """The settings the engine reads from an object or a region; None without its sources."""
    path = os.path.join(root, 'references', HEADERS[engine], 'src/libslic3r/PrintConfig.hpp')
    if not os.path.exists(path): return None
    text, out = open(path, errors='replace').read(), set()
    for name in configs:
        block = re.search(r'PRINT_CONFIG_CLASS_DEFINE\(\s*' + name + r',(.*?)\n\)', text, re.S).group(1)
        out |= set(re.findall(r'^\s*\(\(\s*ConfigOption[^,]*,\s*(\w+)\s*\)\)', block, re.M))
    return out


def spread(name, hand, own, filaments):
    """The hand of a job with its settings given to scopes and a few things added. The same for the same job."""
    rng, out, scopes = random.Random('parts ' + name), {}, set()
    things = {k: rng.choice(THINGS[k]) for k in rng.sample(sorted(THINGS), rng.choice([1, 1, 2, 3, 4]))}
    if filaments > 1 and rng.random() < .5: things['+paint_color'] = f"{rng.choice(sorted(WHERE))}:{rng.choice(['4', '8', '0C'][:filaments])}"
    for k, v in hand.items():
        scope = rng.choice(['', 'object', 'modifier', 'modifier', 'range', 'second', 'other']) if k in own else ''
        if scope: scopes.add(scope)
        out[scope + ':' + k if scope else k] = v
    for scope in sorted(scopes - {'object'}): things.setdefault('+' + scope, rng.choice(THINGS['+' + scope]))
    if filaments > 1:
        for scope in sorted(scopes):
            if rng.random() < .4: out[scope + ':extruder'] = str(rng.randint(1, filaments))
    if '+near' in things and '+other' not in things: things.setdefault('+copy', rng.choice(THINGS['+copy']))
    out.update(things); return out


def sweep(jobs, regions):
    """Each hand twice: its settings given to the object, and those of a region given to a modifier part."""
    for name, base, hand in jobs:
        yield name + 'o', base, {'object:' + k: v for k, v in hand.items()}
        part = {'modifier:' + k: v for k, v in hand.items() if k in regions}
        if part: yield name + 'p', base, {**{k: v for k, v in hand.items() if k not in regions}, **part, '+modifier': 'side'}


def of_scope(hand, scope):
    return {k[len(scope) + 1:]: v for k, v in hand.items() if k.startswith(scope + ':')}


def mesh(body, number):
    points, faces = body
    return (f'  <object id="{number}" type="model">\n   <mesh>\n    <vertices>\n' + ''.join(f'     <vertex x="{x:.6g}" y="{y:.6g}" z="{z:.6g}"/>\n' for x, y, z in points)
            + '    </vertices>\n    <triangles>\n' + ''.join(f'     <triangle v1="{a}" v2="{b}" v3="{c}"/>\n' for a, b, c in faces) + '    </triangles>\n   </mesh>\n  </object>\n')


def placed(turn, scale, x, y, z):
    c, s = (f'{scale * f(math.radians(turn)):.9g}' for f in (math.cos, math.sin))
    return f'{c} {s} 0 -{s} {c} 0 0 0 {scale:.9g} {x:.9g} {y:.9g} {z:.9g}'.replace('--', '')


def of_stl(path):
    """The mesh of a binary STL around the middle of its box: the points in the order they come, each once, and the triangles that have three."""
    with open(path, 'rb') as f: data = f.read()
    index, faces = {}, []
    for n in range(struct.unpack_from('<I', data, 80)[0]):
        v = struct.unpack_from('<9f', data, 96 + 50 * n); faces.append(tuple(index.setdefault(v[k:k + 3], len(index)) for k in (0, 3, 6)))
    middle = [(min(p[k] for p in index) + max(p[k] for p in index)) / 2 for k in range(3)]
    return [tuple(x - m for x, m in zip(p, middle)) for p in index], [t for t in faces if len(set(t)) == 3]

class Project:
    """A project the C++ program wrote: its files, and the mesh among them."""
    VERTICES, TRIANGLES = '    <vertices>\n', '    <triangles>\n'

    def __init__(self, files):
        self.files = [(n, d) for n, d in files if not n.endswith(('.gcode', '.md5', '.png'))]
        self.mesh = next(n for n, _ in self.files if n.startswith('3D/Objects/'))
        text = dict(self.files)[self.mesh].decode()
        points = [tuple(map(float, p)) for p in re.findall(r'<vertex x="([^"]+)" y="([^"]+)" z="([^"]+)"', text)]
        self.head, rest = text.split(self.TRIANGLES, 1); body, self.tail = rest.split('    </triangles>\n', 1)
        self.triangles = body.splitlines()
        corners = [tuple(map(int, t)) for t in re.findall(r'v1="(\d+)" v2="(\d+)" v3="(\d+)"', body)]
        self.middles = [tuple(sum(points[c][k] for c in t) / 3 for k in range(3)) for t in corners]

    @classmethod
    def read(cls, path):
        with zipfile.ZipFile(path) as z: return cls([(i.filename, z.read(i)) for i in z.infolist()])

    def without_mesh(self):
        """The files as text, the mesh without its points and triangles: what `with_mesh` takes."""
        empty = self.head.split(self.VERTICES)[0] + self.VERTICES + '    </vertices>\n' + self.TRIANGLES + '    </triangles>\n' + self.tail
        return {n: empty if n == self.mesh else d.decode() for n, d in self.files}

    @classmethod
    def with_mesh(cls, texts, body):
        points, faces = body
        vertices = ''.join('     <vertex x="%.9g" y="%.9g" z="%.9g"/>\n' % p for p in points); triangles = ''.join('     <triangle v1="%d" v2="%d" v3="%d"/>\n' % t for t in faces)
        fill = lambda t: t.replace(cls.VERTICES, cls.VERTICES + vertices, 1).replace(cls.TRIANGLES, cls.TRIANGLES + triangles, 1)
        return cls([(n, (fill(t) if n.startswith('3D/Objects/') else t).encode()) for n, t in texts.items()])

    def write(self, path, settings, hand):
        """The project with `settings` over its own and the things and scopes of `hand`."""
        own = json.loads(dict(self.files)['Metadata/project_settings.config']); own.update(settings)
        def text_of(k, v): return ','.join([v] * len(own[k])) if isinstance(own.get(k), list) else v
        with zipfile.ZipFile(path + '.new', 'w', zipfile.ZIP_DEFLATED, compresslevel=1) as out:
            for name, data in self.with_things(hand, json.dumps(own, indent=1).encode(), text_of): out.writestr(name, data)
        os.replace(path + '.new', path)

    def with_things(self, hand, settings_json, text_of):
        """The files of the project of `hand`. `text_of` writes a value the way the engine writes it for an object."""
        have = {k[1:]: v for k, v in hand.items() if k.startswith('+')}
        def told(settings, pad): return ''.join(f'{pad}<metadata key={quoteattr(k)} value={quoteattr(text_of(k, v))}/>\n' for k, v in settings.items())
        bodies = [(n, kind, BODIES[have[kind]]) for n, kind in enumerate(PARTS, 11) if kind in have]
        other = {'box': BOX(-6, 6, -5, 5, -8, 8), 'cylinder': cylinder(0, 0, 6, -8, 8)}.get(have.get('other'))
        triangles = list(self.triangles)
        for attribute in ('paint_supports', 'paint_seam', 'paint_color', 'paint_fuzzy_skin'):
            if attribute in have:
                where, code = have[attribute].split(':'); inside = WHERE[where]
                for i, middle in enumerate(self.middles):
                    if inside(*middle): triangles[i] = triangles[i].replace('/>', f' {attribute}="{code}"/>')
        added = ''.join(mesh(body, n) for n, _, body in bodies) + (mesh(other, 21) if other else '')
        model = self.head + '    <triangles>\n' + '\n'.join(triangles) + '\n    </triangles>\n' + self.tail.replace(' </resources>', added + ' </resources>', 1)
        scale, turn, near = float(have.get('scale', 1)), float(have.get('turn', 0)), have.get('near')
        for name, data in self.files:
            if name == self.mesh: data = model.encode()
            elif name == 'Metadata/project_settings.config': data = settings_json
            elif name == '3D/3dmodel.model':
                text = data.decode(); uuid = lambda n: f'{n:08x}-61cb-4c03-9d28-80fed5dfa1dc'
                part = lambda n: f'    <component p:path="/{self.mesh}" objectid="{n}" p:UUID="{uuid(4096 + n)}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n'
                text = text.replace('   </components>', ''.join(part(n) for n, _, _ in bodies) + '   </components>', 1)
                if other: text = text.replace(' </resources>', f'  <object id="20" p:UUID="{uuid(20)}" type="model">\n   <components>\n{part(21)}   </components>\n  </object>\n </resources>', 1)
                item = re.search(r' *<item objectid="2"[^>]*transform="1 0 0 0 1 0 0 0 1 (\S+) (\S+) (\S+)"[^>]*/>\n', text); x, y, z = map(float, item.groups())
                items = f'  <item objectid="2" p:UUID="{uuid(30)}" transform="{placed(turn, scale, x, y, z * scale)}" printable="1"/>\n'
                if 'copy' in have: items += f'  <item objectid="2" p:UUID="{uuid(31)}" transform="{placed(float(have["copy"]), 1, x, y - float(near or 42), z)}" printable="1"/>\n'
                if other: items += f'  <item objectid="20" p:UUID="{uuid(32)}" transform="{placed(0, 1, x, y + float(near or 38), 8)}" printable="1"/>\n'
                data = text.replace(item.group(0), items).encode()
            elif name == 'Metadata/model_settings.config':
                text = data.decode()
                def part_of(n, kind, settings):
                    return (f'    <part id="{n}" subtype="{PARTS.get(kind, "normal_part")}">\n      <metadata key="name" value="{kind}"/>\n      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
                            + told(settings, '      ') + '      <mesh_stat edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>\n    </part>\n')
                own = of_scope(hand, 'object')
                if 'extruder' in own: text = re.sub(r'(    <metadata key="extruder" value=")\d+', r'\g<1>' + own.pop('extruder'), text, count=1)
                text = text.replace('    <part id="1"', told(own, '    ') + '    <part id="1"', 1)
                text = text.replace('  </object>\n', ''.join(part_of(n, kind, of_scope(hand, kind)) for n, kind, _ in bodies) + '  </object>\n', 1)
                if other: text = text.replace('  <plate>', '  <object id="20">\n    <metadata key="name" value="other"/>\n' + told({'extruder': '1', **of_scope(hand, 'other')}, '    ') + part_of(21, 'other', {}) + '  </object>\n  <plate>', 1)
                more = [(2, 1, 501)] * ('copy' in have) + [(20, 0, 502)] * bool(other)
                data = text.replace('  </plate>', ''.join(f'    <model_instance>\n      <metadata key="object_id" value="{o}"/>\n      <metadata key="instance_id" value="{i}"/>\n      <metadata key="identify_id" value="{n}"/>\n    </model_instance>\n' for o, i, n in more) + '  </plate>', 1).encode()
            yield name, data
        if 'range' in have:
            low, high = RANGES[have['range']]; pieces = [(low, high)] if have['range'] != 'two' else [(low, high), (high, high + 7.4)]
            own = {'extruder': '0', **of_scope(hand, 'range')}
            options = ''.join(f'   <option opt_key={quoteattr(k)}>{text_of(k, v)}</option>\n' for k, v in sorted(own.items()))
            yield 'Metadata/layer_config_ranges.xml', ('<?xml version="1.0" encoding="utf-8"?>\n<objects>\n <object id="1">\n' + ''.join(f'  <range min_z="{a}" max_z="{b}">\n{options}  </range>\n' for a, b in pieces) + ' </object>\n</objects>\n').encode()
        if 'profile' in have: yield 'Metadata/layer_heights_profile.txt', f'object_id=1|{PROFILES[have["profile"]]}\n'.encode()
        if 'ears' in have:
            points = ['28 0 -24 6', '-29 8 -24 5', '-29 -8 -24 5', '0 -15 -24 8'][:{'two': 2, 'four': 4}[have['ears']]]
            yield 'Metadata/brim_ear_points.txt', ('brim_points_format_version=0\nobject_id=1|' + ' '.join(points) + '\n').encode()
        if 'stop' in have:
            layers = ''.join(f'<layer top_z="{z}" type="{kind}" extruder="1" color="" extra={quoteattr(extra)} gcode=""/>\n' for z, kind, extra in STOPS[have['stop']])
            yield 'Metadata/custom_gcode_per_layer.xml', f'<?xml version="1.0" encoding="utf-8"?>\n<custom_gcodes_per_layer>\n<plate>\n<plate_info id="1"/>\n{layers}<mode value="SingleExtruder"/>\n</plate>\n</custom_gcodes_per_layer>\n'.encode()
