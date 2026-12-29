#!/usr/bin/env python3
"""Fuzz the settings of one model: the C++ program against slicer_cli-rust.

Every setting the C++ program lists (--list-settings) gets a few values. The pairs (setting, value) are
shuffled into a deck and dealt out, a hand of 1 to 32 per job, on top of the settings of a printer preset, so
that a long run covers every pair and many combinations. Both programs slice the model with the same settings
file. A job passes when the G-code is identical (the line with the time of slicing left out), or when both
programs refuse it with the same exit code and the same sentence. A job both refuse is split in halves, so
that one refused value does not hide the others. A base that differs by itself is reported and left out. A job that differs is reduced to the smallest set of
settings that still differs.

    python3 scripts/parity/benchy_fuzz.py --engine orca --cpp <slicer_cli-orcaslicer> --rust <slicer_cli-rust> \\
        --printer "Voron 2.4 350 0.4 nozzle" --count 200 --seed 1 --out <folder>
    python3 scripts/parity/benchy_fuzz.py --out <folder> --again      # the jobs that did not pass, after a fix
    python3 scripts/parity/benchy_fuzz.py --out <folder> --missing 4  # the values the random hands left out or a refusal hid
    python3 scripts/parity/benchy_fuzz.py --out <folder> --every      # all its jobs, after a change of the default route
    python3 scripts/parity/benchy_fuzz.py --out <folder> --report     # what the folder holds
    python3 scripts/parity/benchy_fuzz.py --out <folder> --export tests/rust-engine/data/benchy_settings.json.gz

--export adds every reduced failure the folder ever had, and those of the folders --failures-of names, with the
answer of this C++ program to the cases tests/rust-engine/benchy_settings.py checks. With --hand it adds these settings
instead ('{}': the base alone) and keeps the model in the file, for tests/rust-engine/model_settings.py.

A --printer may name several filaments ("PRINTER|PROCESS|FILAMENT|FILAMENT"): the infill of its base prints in the
second and the solid infill in the third, the settings that name a filament are varied too, and a value of a filament's
setting goes to all the filaments, to the first or to the last alone.

--route says how the model and the settings reach the program: `model`, the model file with the settings file;
`saved`, a project that holds both, sliced with --project-settings-as-saved; `presets`, the same project loaded over
the presets the program ships, the job's settings listed as the ones the maker changed; `flags`, the model file with
the settings file of the printer, the job's settings as flags; `parts`, a project sliced as saved whose object has
modifier parts, height ranges, paint, copies and settings of its own (benchy_parts.py). Give each route a folder of its own.

Use a C++ program that runs on one worker thread: the engines' own output can depend on the thread count. A
job whose C++ output is not the same twice is set aside as "cpp-varies". The answers of the C++ are kept in
the folder (a hash per job), so a second run with a new Rust build slices only with Rust.
"""
import argparse, base64, concurrent.futures, gzip, hashlib, json, os, random, re, shutil, signal, subprocess, sys, threading, time, zipfile
import benchy_parts

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
BENCHY = os.path.join(ROOT, 'tests/rust-engine/fixtures/3DBenchy.stl')

# Never varied: a post-processing script is a program that would run; the others name presets, files and hosts,
# or describe the machine the base preset stands for.
SKIP = re.compile(r'^(post_process|filename_format|inherits.*|.*_settings_id|compatible_.*|.*print_?host.*|printer_model|'
                  r'printer_variant|printer_notes|.*_notes|notes|printer_technology|.*_gcode|.*gcode_(start|end)|.*_vendor|'
                  r'thumbnails.*|.*_colou?r.*|filament_ids?|filament_type|bed_(shape|custom.*|exclude.*)|printable_.*|'
                  r'extruder_(printable.*|colou?r|offset|variant.*|type)|nozzle_(diameter|volume.*|type)|.*_extruder_variant|.*_extruder_id|'
                  r'wrapping_.*|head_wrap.*|.*thumbnail.*|template_custom.*|printer_structure|upward_.*|default_.*_profile|'
                  r'master_extruder_id|physical_extruder_map|use_3mf|bbl_use_.*|.*_filament(_id)?|filament_map.*|.*_filament_index|'
                  r'print_extruder.*|printer_extruder.*|best_object_pos|parallel_printheads.*|grab_length|support_multi_bed_types)$')
# Settings without a scope in the list that still change the G-code of one plate.
ALSO = {'curr_bed_type', 'has_scarf_joint_seam', 'elefant_foot_min_width'}
# Settings the pattern above names by their ending alone.
KEEP = {'emit_machine_limits_to_gcode', 'high_precision_gcode', 'reduce_infill_retraction'}
# Values for the settings a doubled or halved value would not serve.
VALUES = {
    'layer_height': ['0.08', '0.12', '0.16', '0.2', '0.24', '0.28', '0.3'],
    'initial_layer_print_height': ['0.1', '0.15', '0.2', '0.25', '0.3'],
    'sparse_infill_density': ['0%', '5%', '10%', '15%', '25%', '40%', '70%', '100%'],
    'wall_loops': ['0', '1', '2', '3', '4', '6'],
    'top_shell_layers': ['0', '1', '3', '5', '8'],
    'bottom_shell_layers': ['0', '1', '3', '5', '8'],
    'raft_layers': ['1', '2', '4'],
    'skirt_loops': ['0', '1', '2', '5'],
    'skirt_height': ['1', '3', '10000'],
    'standby_temperature_delta': ['-5', '0', '-40'],
    'support_threshold_angle': ['0', '10', '30', '50', '80'],
    'resolution': ['0', '0.005', '0.012', '0.05'],
    'solid_infill_rotate_template': ['0,90', '15,60,105'],
    'sparse_infill_rotate_template': ['0,90', '15,60,105'],
    'extra_solid_infills': ['5,9,18', '10', '10#2'],
}
# At zero the C++ reads memory nothing has written (Arachne/WallToolPaths.hpp, `class WallToolPathsParams` without
# initial values; OrcaSlicer's has them), so its G-code says nothing.
UNSET_AT_ZERO = {'min_bead_width', 'initial_layer_min_bead_width', 'min_feature_size', 'wall_transition_length', 'wall_transition_filter_deviation'}
# The settings that name a filament: only of use to a base that has several.
FILAMENT_NUMBER = re.compile(r'^(?!filament_).*_filament(_id)?$')
WIDTH = ['0', '0.38', '0.42', '0.45', '0.5', '0.6']
# What must be on for a setting to matter: (settings it stands for, switches to turn on).
SCENES = [
    (r'^(support|tree_support|independent_support|raft|enforce_support|bridge_no_support|max_bridge|thick_bridges)',
     [{'enable_support': '1', 'support_type': 'normal(auto)'}, {'enable_support': '1', 'support_type': 'tree(auto)'}]),
    (r'^raft', [{'raft_layers': '2'}]),
    (r'^ironing', [{'ironing_type': 'top'}, {'ironing_type': 'topmost'}, {'ironing_type': 'solid'}]),
    (r'^brim', [{'brim_type': 'outer_only', 'brim_width': '5'}, {'brim_type': 'auto_brim'}]),
    (r'^(min_bead|min_feature|wall_transition|wall_distribution|wall_maximum|min_length_factor|initial_layer_min_bead)',
     [{'wall_generator': 'arachne'}]),
    (r'^(seam_slope|scarf|has_scarf)', [{'seam_slope_type': 'external'}, {'seam_slope_type': 'all'}]),
    (r'^(skirt|draft|min_skirt|single_loop_draft)', [{'skirt_loops': '2'}]),
    (r'^spiral', [{'spiral_mode': '1', 'wall_loops': '1', 'top_shell_layers': '0', 'sparse_infill_density': '0%'}]),
    (r'^(lattice|lateral_lattice|infill_overhang|sub_surface|skin_infill|skeleton|locked|infill_lock|symmetric_infill)',
     [{'sparse_infill_pattern': 'locked-zag'}, {'sparse_infill_pattern': '2dlattice'}, {'sparse_infill_pattern': 'lateral-lattice'}]),
    (r'^(overhang|enable_overhang|slowdown_for_curled)', [{'enable_overhang_speed': '1'}]),
    (r'^interlocking', [{'interlocking_beam': '1'}]),
    (r'^fuzzy_skin_', []),
]
STEPS = {'mm': ['0.1', '0.4', '1', '3'], 'mm/s': ['20', '60', '150'], 'mm/s²': ['500', '2000', '6000'], '%': ['5', '25', '60', '100'],
         '°': ['15', '45', '90'], '°C': ['40', '60'], 's': ['2', '10', '30'], 'layers': ['1', '3', '10']}


def stop_with_children(pid):
    """A program behind a shell script is stopped with the script."""
    for child in subprocess.run(['pgrep', '-P', str(pid)], capture_output=True, text=True).stdout.split(): stop_with_children(int(child))
    try: os.kill(pid, signal.SIGKILL)
    except ProcessLookupError: pass


def number(x):
    return f'{x:.4f}'.rstrip('0').rstrip('.') or '0'


def filaments_of(base):
    names = base.get('filament_settings_id')
    return len(names) if isinstance(names, list) else 1


def names_a_filament(s, base):
    return filaments_of(base) > 1 and s['type'] == 'int' and s.get('scope') == 'process' and bool(FILAMENT_NUMBER.match(s['key']))


def values_of(s, base):
    """The values to try for one setting of --list-settings, the value of the base left out."""
    key, kind = s['key'], s['type'].rstrip('s') if s['type'] != 'floats_or_percents' else 'float_or_percent'
    now = base.get(key, s.get('default', ''))
    if isinstance(now, list): now = now[0] if now else s.get('default', '')
    now = str(now)
    if key in VALUES: out = VALUES[key]
    elif names_a_filament(s, base): out = [str(n) for n in range(max(0, int(s.get('min') or 0)), filaments_of(base) + 1)]
    elif kind == 'bool': out = ['0', '1']
    elif s.get('enum') and kind == 'enum': out = [str(e['value']) for e in s['enum']]
    elif kind in ('float', 'int', 'percent', 'float_or_percent'):
        lo, hi = s.get('min', -1e9), s.get('max', 1e9)
        if key.endswith('line_width'): out = WIDTH + (['110%'] if kind == 'float_or_percent' else [])
        else:
            if now in ('nil', ''):  # a filament's own value for a setting of the printer, not set
                over = base.get(key.replace('filament_', '', 1), '0'); now = str((over or ['0'])[0] if isinstance(over, list) else over)
            m = re.match(r'^(-?[\d.]+)(%?)$', now)
            if not m: return []
            v, unit = float(m.group(1)), m.group(2) or ('%' if kind == 'percent' else '')
            nums = [float(x) for x in STEPS.get('%' if unit else s.get('unit', ''), ['1', '2', '5'])] if v == 0 else [0, v * .5, v * .8, v * 1.25, v * 2]
            nums = [min(max(n, lo), hi) for n in nums]
            out = [(str(round(n)) if kind == 'int' else number(n)) + unit for n in nums]
    else: return []
    return [v for v in dict.fromkeys(out) if v != now]


def deck_of(settings, base, engine):
    deck = []
    for s in settings:
        k = s['key']
        if SKIP.match(k) and k not in KEEP and not names_a_filament(s, base) or not (s.get('scope') or k in ALSO) or s.get('refused_as_flag') and k not in base: continue
        deck += [(k, v) for v in values_of(s, base) if engine == 'orca' or k not in UNSET_AT_ZERO or v.rstrip('%') != '0']
    return deck


def deal(deck, known, seed, count, start, no_fuzzy, size_of=None):
    """The hands of the jobs `start`..`start+count`: the same for the same seed whatever part of them is asked for.
    With `size_of` the deck is dealt once, in hands of that size, and `count` is not read."""
    rng, out, pile, scenes = random.Random(f'deal {seed}'), [], [], [(re.compile(p), c) for p, c in SCENES]
    enums = {s['key']: {str(e['value']) for e in s.get('enum') or []} for s in known.values()}
    def usable(scene): return all(k in known and (not enums[k] or v in enums[k]) for k, v in scene.items())
    if size_of:
        pile = [c for c in deck if not (no_fuzzy and c[0].startswith('fuzzy_skin'))]; rng.shuffle(pile)
    for i in range(len(pile) if size_of else start + count):
        hand, size, late = {}, size_of or rng.choice([1, 2, 4, 8, 12, 16, 24, 32]), []
        if size_of and not pile: break
        while len(hand) < size and (pile or not size_of):
            if not pile:
                pile = [c for c in deck if not (no_fuzzy and c[0].startswith('fuzzy_skin'))]; rng.shuffle(pile)
            k, v = pile.pop()
            if k in hand: late.append((k, v)); size -= 1
            else: hand[k] = v
        pile = late + pile
        for pattern, choices in scenes:
            fit = [c for c in choices if usable(c)]
            if fit and any(pattern.match(k) for k in hand):
                for k, v in rng.choice(fit).items(): hand.setdefault(k, v)
        if i >= start: out.append((f'{seed}-{i}', hand))
    return out


# --no-thumbnails: the G-code is compared without its pictures.
NO_THUMBNAILS = False


def gcode_of(engine, path, pictures=True):
    """The G-code of one slice without what differs from run to run, and without its thumbnails for `pictures=False`."""
    with open(path, 'rb') as f: data = b''.join(l for l in f if not l.startswith(b'; generated by '))
    # Snapmaker Orca's PrintObject::id is a member nothing sets unless the objects are labelled: what the memory held.
    if engine == 'snapmaker': data = re.sub(rb'(?m)^(; (?:stop )?printing object .* id:)\d{7,}( copy \d+)$', rb'\g<1>0\2', data)
    if NO_THUMBNAILS or not pictures: data = re.sub(rb'(?ms)^; THUMBNAIL_BLOCK_START\n.*?^; THUMBNAIL_BLOCK_END\n\n?', b'', data)
    return data


class Fuzz:
    def __init__(self, a):
        self.a, self.lock, self.known = a, threading.Lock(), []
        self.base, self.settings, self.project = {}, {}, {}
        os.makedirs(os.path.join(a.out, 'cpp'), exist_ok=True)
        self.env = {'cpp': dict(os.environ), 'rust': dict(os.environ, UNFINISHED_ENGINE='1')}
        for who, pairs in (('cpp', a.cpp_env), ('rust', a.rust_env)):
            self.env[who].update(p.split('=', 1) for p in pairs)

    # ---- the settings and the bases, both from the C++ program
    def load(self):
        f = os.path.join(self.a.out, 'settings.json')
        if not os.path.exists(f):
            t = subprocess.run([self.a.cpp, '--list-settings'], capture_output=True, check=True).stdout
            open(f, 'wb').write(t)
        self.settings = {s['key']: s for s in json.load(open(f))['settings']}
        for name in self.a.printer:
            f = os.path.join(self.a.out, 'base-' + re.sub(r'[^\w.]+', '_', name) + '.json')
            if not os.path.exists(f) or self.a.route in ('saved', 'presets', 'parts') and not os.path.exists(f + '.3mf'): self.make_base(name, f)
            self.base[name] = json.load(open(f)); self.project[name] = f + '.3mf'
        for f in self.a.base: self.base[os.path.basename(f)] = json.load(open(f))
        if not self.base: sys.exit('name at least one --printer or --base')

    def make_base(self, name, f):
        """"<printer>[|<process>[|<filament>...]]" as the settings of the project the C++ program exports for it."""
        w = f + '.d'; shutil.rmtree(w, ignore_errors=True); os.makedirs(w)
        parts = name.split('|'); names = ['--printer-preset', '--process-preset'] + ['--filament-preset'] * max(0, len(parts) - 2)
        flags = [x for flag, value in zip(names, parts) if value for x in (flag, value)]
        r = subprocess.run([self.a.cpp, self.a.model, '--slice', '1', '--outputdir', w, '--no-plate-pictures', '--export-3mf', 'base.3mf'] + flags,
                           capture_output=True, text=True, errors='replace')
        project = os.path.join(w, 'base.3mf')
        if os.path.exists(project): shutil.copy(project, f + '.3mf')
        if r.returncode or not os.path.exists(project): sys.exit(f'{name}: no base: {self.sentence(r.stdout + r.stderr) or r.returncode}')
        with zipfile.ZipFile(project) as z: b = json.loads(z.read('Metadata/project_settings.config'))
        for k in ('different_settings_to_system', 'inherits_group', 'from', 'name', 'version'): b.pop(k, None)
        for n, role in ((2, 'sparse_infill'), (3, 'solid_infill')):
            key = next((k for k in (role + '_filament', role + '_filament_id') if k in b), None)
            if key and n <= filaments_of(b): b[key] = str(n)
        # a start G-code may draw random numbers, which differ from run to run: the lower bound stands for them
        fixed = lambda x: [fixed(y) for y in x] if isinstance(x, list) else re.sub(r'\{\s*random\(\s*(-?[\d.]+)\s*,[^()]*\)\s*\}', r'\1', x) if isinstance(x, str) else x
        b = {k: fixed(v) if 'gcode' in k else v for k, v in b.items()}
        json.dump(b, open(f, 'w'), indent=1, sort_keys=True); shutil.rmtree(w)

    # ---- one slice
    @staticmethod
    def sentence(text):
        # the engine's log also begins lines with "Error": those of the organic supports are no refusal
        return '\n'.join(l for l in text.splitlines()
                         if (l.startswith('Error') or ' error: ' in l or ' failed (' in l) and 'Potentially lost branch' not in l)[:2000]

    @staticmethod
    def events(text, *paths):
        """The events of a run, without the engine's log lines (docs/cli-reference.md: `engine_log`), which the Rust program does not have."""
        for path, name in paths: text = text.replace(path, name)
        lines = {l.split(' ', 1)[1] for l in text.splitlines() if l.startswith('[[SLICER_EVENT]] ')}
        return sorted(json.dumps(e, sort_keys=True) for e in map(json.loads, lines) if e.get('event') != 'engine_log')

    @staticmethod
    def result_of(path, *paths):
        """The entries of a result.json, one line each, without the times the programs took."""
        def entries(at, x):
            if isinstance(x, dict) and x: return [e for k in sorted(x) if k not in ('prepare_time', 'export_time', 'sliced_time') for e in entries(f'{at}.{k}', x[k])]
            if isinstance(x, list) and x: return [e for i, y in enumerate(x) for e in entries(f'{at}[{i}]', y)]
            return [f'{at} = {json.dumps(x)}']
        if not os.path.exists(path): return ['no result.json']
        with open(path, errors='replace') as f: text = f.read()
        for one, name in paths: text = text.replace(one, name)
        return entries('result', json.loads(text))

    def bundle(self, base, hand):
        b = dict(self.base[base])
        for k, v in hand.items():
            if k[0] == '+' or ':' in k: continue  # of the route `parts`
            now, vector = b.get(k), self.settings.get(k, {}).get('vector')
            if not (isinstance(now, list) or vector): b[k] = v; continue
            count, filaments = max(1, len(now) if isinstance(now, list) else 1), filaments_of(b)
            b[k] = [v] * count
            if filaments > 1 and count >= filaments and self.settings.get(k, {}).get('scope') == 'filament':
                each, whose = count // filaments, hashlib.sha256(f'{k}={v}'.encode()).digest()[0] % 4
                if whose == 1: b[k][each:] = now[each:]
                if whose == 2: b[k][:count - each] = now[:count - each]
        return b

    def flags(self, base, hand):
        """--key=value for each setting. A list is given whole or, for every second one, by its first value alone."""
        given = []
        for n, (k, v) in enumerate(self.bundle(base, hand).items()):
            if k not in hand: continue
            rows = v if isinstance(v, list) else [v]
            if n % 2: rows = rows[:1]
            given.append('--' + k.replace('_', '-') + '=' + (';' if self.settings.get(k, {}).get('type') == 'strings' else ',').join(rows))
        return given

    def write_project(self, path, base, hand):
        """The base's project with the job's settings, stated as changed (`different_settings_to_system`: the process, each
        filament, the printer) for the route `presets`."""
        if self.a.route == 'parts':
            with self.lock:
                if isinstance(self.project[base], str): self.project[base] = benchy_parts.Project.read(self.project[base])
            self.project[base].write(path, self.bundle(base, hand), hand); return
        with zipfile.ZipFile(self.project[base]) as z, zipfile.ZipFile(path + '.new', 'w', zipfile.ZIP_DEFLATED) as out:
            for item in z.infolist():
                data = z.read(item)
                if item.filename == 'Metadata/project_settings.config':
                    own = json.loads(data); own.update(self.bundle(base, hand)); changed = {'process': [], 'filament': [], 'printer': []}
                    for k in hand: changed.get(self.settings.get(k, {}).get('scope'), changed['process']).append(k)
                    filaments = max(1, len(own.get('filament_settings_id') or []))
                    own['different_settings_to_system'] = [';'.join(sorted(changed[k])) for k in ['process'] + ['filament'] * filaments + ['printer']]
                    data = json.dumps(own, indent=1).encode()
                out.writestr(item, data)
        os.replace(path + '.new', path)

    def slice(self, who, base, hand, folder):
        os.makedirs(folder, exist_ok=True)
        config, out = os.path.join(folder, 'settings.json'), os.path.join(folder, who + '.gcode')
        if os.path.exists(out): os.remove(out)
        sliced = os.path.join(folder, 'out-' + who); shutil.rmtree(sliced, ignore_errors=True); os.makedirs(sliced)
        call = ['--config', config, '-o', out, self.a.model]
        if self.a.route == 'model':
            with open(config, 'w') as f: json.dump(self.bundle(base, hand), f, indent=1, sort_keys=True)
        elif self.a.route == 'flags':
            with open(config, 'w') as f: json.dump(self.bundle(base, {}), f, indent=1, sort_keys=True)
            call = self.flags(base, hand) + call
        else:
            project = os.path.join(folder, 'model.3mf'); self.write_project(project, base, hand)
            to = ['--slice', '1', '--outputdir', sliced] if self.a.result else ['-o', out]
            call = (['--project-settings-as-saved'] if self.a.route in ('saved', 'parts') else []) + [*to, project]
        cmd = [self.a.cpp] if who == 'cpp' else [self.a.rust, '--engine', self.a.engine]
        tmp = os.path.join(folder, 'tmp-' + who); os.makedirs(tmp, exist_ok=True)
        env = dict(self.env[who], TMPDIR=tmp)
        # fuzzy skin draws its numbers layer by layer: one worker draws them in the order of the C++ program's one worker
        if who == 'rust' and (self.bundle(base, hand).get('fuzzy_skin', 'none') not in ('none', 'disabled_fuzzy') or any('fuzzy' in k for k in hand if k[0] == '+' or ':' in k)): env['RAYON_NUM_THREADS'] = '1'
        t = time.time()
        try:
            with subprocess.Popen(cmd + call, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, errors='replace',
                                  env=env, cwd=folder) as p:
                try: said, complained = p.communicate(timeout=self.a.timeout)
                except subprocess.TimeoutExpired: stop_with_children(p.pid); p.communicate(); raise
            code, text = p.returncode, self.sentence(said + '\n' + complained)
            complained = '\n'.join(l for l in complained.splitlines() if 'Engine resources:' not in l)  # a path of each program
            if code and not text: text = '\n'.join([l for l in complained.splitlines() if 'panicked' in l or l.startswith('libc++')] or complained.splitlines()[-2:])[:500]
        except subprocess.TimeoutExpired: code, text = 'timeout', ''
        shutil.rmtree(tmp, ignore_errors=True)
        ans = {'code': code, 'text': text.replace(folder, ''), 'seconds': round(time.time() - t, 1)}
        if self.a.events and code != 'timeout': ans['events'] = self.events(said + '\n' + complained, (out, 'out.gcode'), (sliced, 'out'), (tmp, ''), (folder, ''))
        if self.a.result and code != 'timeout':
            ans['events'] = ans.get('events', []) + self.result_of(os.path.join(sliced, 'result.json'), (sliced, 'out'), (folder, ''))
            if os.path.exists(os.path.join(sliced, 'plate_1.gcode')): os.replace(os.path.join(sliced, 'plate_1.gcode'), out)
        shutil.rmtree(sliced, ignore_errors=True)
        if code == 0 and os.path.exists(out):
            data = gcode_of(self.a.engine, out)
            ans['hash'] = hashlib.sha256(data).hexdigest(); ans['lines'] = data.count(b'\n')
            open(out, 'wb').write(data)
        return ans

    def cpp(self, base, hand, folder):
        name = hashlib.sha256((json.dumps(self.bundle(base, hand), sort_keys=True) + ('' if self.a.route == 'model' else self.a.route + (json.dumps(hand, sort_keys=True) if self.a.route == 'parts' else ' '.join(sorted(hand))))).encode()).hexdigest()[:24]
        f = os.path.join(self.a.out, 'cpp', name + ('-result' if self.a.result else '') + '.json')
        if os.path.exists(f):
            ans = json.load(open(f))
            if not (self.a.events or self.a.result) or 'events' in ans or ans['code'] == 'timeout': return ans
        ans = self.slice('cpp', base, hand, folder)
        with open(f + '.new', 'w') as g: json.dump(ans, g)
        os.replace(f + '.new', f); return ans

    def kind(self, base, hand, folder):
        c = self.cpp(base, hand, folder)
        if c['code'] == 'timeout': return 'cpp-timeout', c, {}
        if isinstance(c['code'], int) and c['code'] < 0: return 'cpp-crash', c, {}
        r = self.slice('rust', base, hand, folder)
        if c['code'] == 0 and r['code'] == 0: k = 'same' if c.get('hash') == r.get('hash') else 'differs'
        elif c['code'] == 0: k = 'rust-timeout' if r['code'] == 'timeout' else 'rust-refuses' if r['code'] in (1, 253, 255) or str(r['text']).startswith('Error') else 'rust-crash'
        elif r['code'] == 0: k = 'cpp-refuses'
        else: k = 'same-refusal' if (c['code'], c['text']) == (r['code'], r['text']) else 'other-refusal'
        if k.startswith('same') and c.get('events') != r.get('events'):
            k = 'other-events'
            c, r = ({**x, 'text': '\n'.join(e for e in x.get('events', []) if e not in y.get('events', []))} for x, y in ((c, r), (r, c)))
        return k, c, r

    # ---- where the two outputs part
    def first_difference(self, base, hand, folder):
        if not os.path.exists(os.path.join(folder, 'cpp.gcode')): self.slice('cpp', base, hand, folder)
        c, r = (open(os.path.join(folder, w + '.gcode'), errors='replace').read().split('\n') for w in ('cpp', 'rust'))
        n = next((i for i, (x, y) in enumerate(zip(c, r)) if x != y), min(len(c), len(r)))
        layer = sum(1 for l in c[:n] if l.startswith(('; CHANGE_LAYER', ';LAYER_CHANGE')))
        part = next((l for l in reversed(c[:n]) if l.startswith(('; FEATURE:', ';TYPE:'))), '')
        return {'line': n + 1, 'layer': layer, 'part': part, 'before': c[max(0, n - 2):n], 'cpp': c[n:n + 3], 'rust': r[n:n + 3],
                'lines': [len(c), len(r)], 'at_same_place': sum(x != y for x, y in zip(c, r))}

    # ---- a job
    def bad(self, kind): return kind in ('differs', 'rust-refuses', 'rust-crash', 'rust-timeout', 'cpp-refuses', 'other-refusal', 'other-events')

    def reduce(self, base, hand, kind, folder):
        """Delta debugging: the smallest part of the hand that still gives this kind of failure."""
        keys, runs, n = list(hand), 0, 2
        while len(keys) > 1 and runs < self.a.reduce_runs:
            size, found = max(1, len(keys) // n), False
            for i in range(0, len(keys), size):
                rest = keys[:i] + keys[i + size:]
                if not rest: continue
                runs += 1
                if self.kind(base, {k: hand[k] for k in rest}, folder)[0] == kind: keys, n, found = rest, max(2, n - 1), True; break
                if runs >= self.a.reduce_runs: break
            if not found:
                if size == 1: break
                n = min(len(keys), n * 2)
        return {k: hand[k] for k in keys}

    def explained(self, base, hand, folder):
        """A reduced failure this hand holds whole, when the hand passes without it."""
        with self.lock: known = [k for k in self.known if k['base'] == base or len(self.base) == 1 or len(k['why']) <= 3]
        for k in known:
            if k['why'] and all(hand.get(x) == v for x, v in k['why'].items()):
                rest = dict(hand)
                for x in k['why']: rest.pop(x)
                if self.kind(base, rest, folder)[0] in ('same', 'same-refusal'): return k['job']
        return None

    def job(self, name, base, hand):
        folder = os.path.join(self.a.out, 'work', name); os.makedirs(folder, exist_ok=True)
        kind, c, r = self.kind(base, hand, folder); out = {'job': name, 'base': base, 'kind': kind, 'hand': hand}
        if kind == 'same': out['lines'] = c['lines']
        out['seconds'] = [c.get('seconds'), r.get('seconds')]
        if kind in ('same-refusal', 'cpp-crash'): out['text'] = c['text'][:300]
        if kind == 'differs' and self.slice('cpp', base, hand, folder).get('hash') != c.get('hash'): out['kind'] = kind = 'cpp-varies'
        if self.bad(kind):
            why = self.explained(base, hand, folder)
            if why: out['known'] = why
            else:
                small = self.reduce(base, hand, kind, folder) if self.a.reduce_runs else hand
                _, c, r = self.kind(base, small, folder)
                if kind == 'differs' and os.path.exists(os.path.join(folder, 'cpp.gcode')): os.remove(os.path.join(folder, 'cpp.gcode'))
                out.update(why=small, texts=[c.get('text'), r.get('text')], codes=[c.get('code'), r.get('code')])
                if kind == 'differs': out['first'] = self.first_difference(base, small, folder)
                with self.lock: self.known.append(out)
        if not self.a.keep or not self.bad(kind): shutil.rmtree(folder, ignore_errors=True)
        with self.lock:
            with open(os.path.join(self.a.out, 'results.jsonl'), 'a') as f: f.write(json.dumps(out) + '\n')
            if kind not in ('same', 'same-refusal'): print(line_of(out), flush=True)
        # a refused hand hides its other settings: its halves are jobs of their own
        if kind == 'same-refusal' and len(hand) > 1:
            keys = list(hand); half = len(keys) // 2
            return [(name + 'a', base, {k: hand[k] for k in keys[:half]}), (name + 'b', base, {k: hand[k] for k in keys[half:]})]
        return []

    def bases_that_pass(self):
        """A base that differs without any change would make every job of it differ: it is reported once and left out."""
        good = []
        for b in self.base:
            folder = os.path.join(self.a.out, 'work', 'base-' + re.sub(r'[^\w.]+', '_', b)); kind, c, r = self.kind(b, {}, folder)
            if kind == 'same': good.append(b); shutil.rmtree(folder, ignore_errors=True); continue
            o = {'job': 'base', 'base': b, 'kind': kind}
            if kind == 'differs': o['first'] = self.first_difference(b, {}, folder)
            else: o.update(texts=[c.get('text'), r.get('text')], codes=[c.get('code'), r.get('code')])
            print(line_of(o) + '\n      its jobs are left out', flush=True)
        return good

    def export(self, path, folders):
        """The reduced failures of the folders with the answers of the C++ program, added to the file `path`."""
        data = json.loads(gzip.decompress(open(path, 'rb').read())) if os.path.exists(path) else {'bases': {}, 'cases': []}
        whys = {(o['base'], json.dumps(o['why'], sort_keys=True)) for f in ([] if self.a.hand else folders) for o in map(json.loads, open(os.path.join(f, 'results.jsonl')))
                if o.get('why') and self.bad(o['kind']) and o['base'] in self.base
                and not any(k in UNSET_AT_ZERO and v.rstrip('%') == '0' for k, v in o['why'].items())}
        model = ''
        if self.a.hand:
            whys = {(b, json.dumps(json.loads(h), sort_keys=True)) for b in self.base for h in self.a.hand}
            model = os.path.basename(self.a.model)
            data.setdefault('models', {})[model] = base64.b64encode(gzip.compress(open(self.a.model, 'rb').read(), mtime=0)).decode()
        parts, projects = self.a.route == 'parts', {}
        if parts:  # the mesh is not exported: the projects of the answers have the one the test makes of the model
            body = benchy_parts.of_stl(self.a.model)
            for b in sorted({b for b, _ in whys}):
                projects[b] = benchy_parts.Project.read(self.project[b]).without_mesh(); self.project[b] = benchy_parts.Project.with_mesh(projects[b], body)
                own = json.loads(projects[b]['Metadata/project_settings.config'])
                projects[b]['Metadata/project_settings.config'] = json.dumps({k: v for k, v in own.items() if k not in self.base[b]})
        def answer(n, base, hand):
            folder = os.path.join(self.a.out, 'work', f'export-{n}'); c = self.slice('cpp', base, hand, folder) if parts else self.cpp(base, hand, folder)
            shutil.rmtree(folder, ignore_errors=True); return c
        with concurrent.futures.ThreadPoolExecutor(self.a.jobs) as pool:
            answers = [(b, json.loads(w), pool.submit(answer, n, b, json.loads(w))) for n, (b, w) in enumerate(sorted(whys))]
            for base, hand, c in answers:
                c, name = c.result(), f'{self.a.engine}: {base}'
                if c['code'] == 'timeout' or c['code'] < 0: print(f'left out, the C++ gives no answer: {name} {hand}'); continue
                bundle = self.bundle(base, hand); own = {k: v for k, v in hand.items() if k[0] == '+' or ':' in k}
                if parts and data['bases'].get(name, {}).get('settings', self.base[base]) != self.base[base]: name += ' (project)'
                data['bases'][name] = {**data['bases'].get(name, {}), 'engine': self.a.engine, 'settings': self.base[base], **({'project': projects[base]} if parts else {})}
                case = {**({'model': model} if model else {}), 'base': name, 'settings': {k: bundle[k] for k in sorted(hand) if k not in own}, **({'parts': own} if parts else {}), **{k: c[k] for k in ('code', 'text', 'lines', 'hash') if c.get(k) not in (None, '')}}
                data['cases'] = [o for o in data['cases'] if (o.get('model', ''), o['base'], o['settings'], o.get('parts')) != (model, name, case['settings'], case.get('parts'))] + [case]
        if not model:
            with open(self.a.model, 'rb') as f: data['model'] = hashlib.sha256(f.read()).hexdigest()
        data['cases'].sort(key=lambda o: json.dumps(o, sort_keys=True))
        with open(path, 'wb') as f: f.write(gzip.compress(json.dumps(data, sort_keys=True).encode(), mtime=0))
        print(f"{len(data['cases'])} cases of {len(data['bases'])} bases in {path}")

    def run(self, jobs):
        with concurrent.futures.ThreadPoolExecutor(self.a.jobs) as pool:
            going = {pool.submit(self.job, *j) for j in jobs}
            while going:
                done, going = concurrent.futures.wait(going, return_when=concurrent.futures.FIRST_COMPLETED)
                for d in done: going |= {pool.submit(self.job, *j) for j in d.result()}


def line_of(o):
    t = f"{o['job']} [{o['base']}] {o['kind']}"
    if o.get('known'): return t + f": as {o['known']}"
    if 'why' in o: t += ': ' + ' '.join(f'{k}={v}' for k, v in o['why'].items())
    if 'first' in o:
        f = o['first']; t += f"\n    line {f['line']}, layer {f['layer']} {f['part']}, lines {f['lines'][0]}/{f['lines'][1]}\n      C++  {f['cpp'][:1]}\n      Rust {f['rust'][:1]}"
    elif 'texts' in o: t += f"\n      C++  {o['codes'][0]} {o['texts'][0]!r}\n      Rust {o['codes'][1]} {o['texts'][1]!r}"
    return t


def results(out):
    """The last result of every job."""
    f, r = os.path.join(out, 'results.jsonl'), {}
    for l in open(f) if os.path.exists(f) else []: o = json.loads(l); r[o['job'], o['base']] = o
    return r


def report(out, show):
    r = results(out).values(); count, seen = {}, set()
    for o in r:
        count[o['kind']] = count.get(o['kind'], 0) + 1
        if o['kind'] == 'same': seen |= set(o['hand'].items())
    if show:
        for o in r:
            if 'why' in o: print(line_of(o))
    print(', '.join(f'{k} {n}' for k, n in sorted(count.items(), key=lambda x: -x[1])))
    print(f'{len(seen)} values of {len({k for k, _ in seen})} settings are in a job with identical G-code')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--engine', choices=['bambu', 'orca', 'snapmaker']); p.add_argument('--cpp'); p.add_argument('--rust')
    p.add_argument('--printer', action='append', default=[], metavar='"PRINTER[|PROCESS[|FILAMENT...]]"', help='a preset the base settings come from; repeat for more')
    p.add_argument('--base', action='append', default=[], help='a settings file (JSON) as the base; repeat for more')
    p.add_argument('--model', default=BENCHY); p.add_argument('--out', required=True)
    p.add_argument('--seed', type=int, default=1); p.add_argument('--start', type=int, default=0); p.add_argument('--count', type=int, default=100)
    p.add_argument('--jobs', type=int, default=3, help='slices at the same time'); p.add_argument('--timeout', type=int, default=300)
    p.add_argument('--reduce-runs', type=int, default=60, help='at most this many slices to reduce one failure; 0: do not reduce')
    p.add_argument('--cpp-env', action='append', default=[], metavar='NAME=VALUE'); p.add_argument('--rust-env', action='append', default=[], metavar='NAME=VALUE')
    p.add_argument('--fuzzy-skin', action='store_true', help='vary fuzzy skin too: only for programs that both take a fixed seed (--cpp-env, --rust-env)')
    p.add_argument('--missing', type=int, default=0, metavar='SIZE', help='instead of random hands (route `parts`: once on the object and once on a modifier): every value no job with identical G-code of the folder holds yet, once, in hands of SIZE')
    p.add_argument('--no-thumbnails', action='store_true', help='leave the pictures in the G-code out of the comparison')
    p.add_argument('--events', action='store_true', help='compare the events of the two programs too, but those of the engine\'s log')
    p.add_argument('--result', action='store_true', help='routes with a project: slice with --slice 1 --outputdir and compare result.json too')
    p.add_argument('--keep', action='store_true', help='keep the G-code of the jobs that fail'); p.add_argument('--only', help='only the jobs of this name')
    p.add_argument('--again', action='store_true', help='the jobs that did not pass, once more'); p.add_argument('--every', action='store_true', help='all the jobs of the folder, once more')
    p.add_argument('--route', choices=['model', 'saved', 'presets', 'flags', 'parts'], default='', help='see above (default: model)'); p.add_argument('--report', action='store_true')
    p.add_argument('--export', metavar='FILE', help='see above'); p.add_argument('--failures-of', action='append', default=[], metavar='FOLDER')
    p.add_argument('--hand', action='append', default=[], metavar='JSON', help='with --export: see above; repeat for more')
    a = p.parse_args(); a.out = os.path.abspath(a.out); a.model = os.path.abspath(a.model); saved = os.path.join(a.out, 'run.json')
    global NO_THUMBNAILS
    NO_THUMBNAILS = a.no_thumbnails
    if a.report: return report(a.out, True)
    if os.path.exists(saved):
        for k, v in json.load(open(saved)).items():
            if not getattr(a, k): setattr(a, k, v)
    a.route = a.route or 'model'
    if not (a.engine and a.cpp and a.rust): p.error('--engine, --cpp and --rust are needed')
    if not os.path.exists(a.model): p.error(f'no model {a.model}: --model names another copy')
    a.cpp, a.rust = os.path.abspath(a.cpp), os.path.abspath(a.rust)
    if a.result and a.route not in ('saved', 'presets', 'parts'): p.error('--result is for the routes saved, presets and parts')
    os.makedirs(a.out, exist_ok=True)
    json.dump({k: getattr(a, k) for k in ('engine', 'cpp', 'rust', 'printer', 'base', 'cpp_env', 'rust_env', 'fuzzy_skin', 'route')}, open(saved, 'w'), indent=1)
    z = Fuzz(a); z.load(); had = results(a.out); bases = list(z.base)
    if a.export: return z.export(a.export, [a.out] + a.failures_of)
    if a.again or a.every or a.only:
        jobs = [(o['job'], o['base'], o['hand']) for o in had.values()
                if a.every and o['job'][-1].isdigit() or a.again and z.bad(o['kind']) or o['job'] == a.only]
    else:
        deck = {b: deck_of(z.settings.values(), z.base[b], z.a.engine) for b in bases}; jobs = []
        if a.route == 'parts':
            own = benchy_parts.own_settings(a.engine, ROOT) or {k for k, s in z.settings.items() if s.get('scope') == 'process'}
            deck = {b: [c for c in deck[b] if c[0] in own] for b in bases}
        print(f"{len({k for d in deck.values() for k, _ in d})} settings, {max(len(d) for d in deck.values())} values, {len(bases)} base(s)")
        if a.missing:
            seen = {c for o in had.values() if o['kind'] == 'same' for c in o['hand'].items()}; left = {}
            for b in bases:
                for c in deck[b]:
                    if c not in seen: left.setdefault(c, []).append(b)
            print(f'{len(left)} values are in no job with identical G-code')
            part = {b: [] for b in bases}
            for c, fit in left.items(): min((part[b] for b in fit), key=len).append(c)
            for b in bases: jobs += [(f'm{a.missing}-{bases.index(b)}-{name}', b, hand) for name, hand in deal(part[b], z.settings, a.seed, 0, 0, not a.fuzzy_skin, a.missing)]
        for n, b in enumerate([] if a.missing else bases):
            jobs += [(name, b, hand) for i, (name, hand) in enumerate(deal(deck[b], z.settings, a.seed, a.count, a.start, not a.fuzzy_skin), a.start) if i % len(bases) == n]
        if a.route == 'parts':
            regions = benchy_parts.own_settings(a.engine, ROOT, ('PrintRegionConfig',)) or own
            jobs = list(benchy_parts.sweep(jobs, regions)) if a.missing else [(name, b, benchy_parts.spread(name, hand, own, filaments_of(z.base[b]))) for name, b, hand in jobs]
        jobs = [j for j in jobs if (j[0], j[1]) not in had]
        z.known = [o for o in had.values() if o.get('why')]
    good = z.bases_that_pass(); jobs = [j for j in jobs if j[1] in good]
    t = time.time(); z.run(jobs); print(f'{len(jobs)} jobs in {(time.time() - t) / 60:.1f} min'); report(a.out, False)


if __name__ == '__main__': main()
