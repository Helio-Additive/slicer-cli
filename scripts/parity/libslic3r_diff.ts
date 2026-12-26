#!/usr/bin/env bun
// Writes libslic3r.diff: the C++ libslic3r of Bambu Studio against OrcaSlicer's or Snapmaker Orca's,
// each at the commit this repository pins under references/. The Rust engine is a port of Bambu
// Studio's libslic3r, so this diff is the list of what another engine does differently.
//
//   bun scripts/parity/libslic3r_diff.ts <orca|snapmaker> [--with-overrides] [--out <file>]
//
// or `bun run diff` in crates/libslic3r-orca or crates/libslic3r-snapmaker. Needs Bun and git only.
//
// A reference that is checked out as a submodule is read where it is. One that is not is fetched
// into target/engine-sources/: the pinned commit alone, and of its files only src/libslic3r.
// Nothing under references/ is written to.
//
// --with-overrides compares what the C++ programs compile: each side's files from this
// repository's override layer (libslic3r/<engine>/libslic3r/) take the place of the reference's.
import { $ } from "bun";
import { existsSync } from "node:fs";
import { mkdir, rm } from "node:fs/promises";
import { devNull } from "node:os";
import { basename, delimiter, join, relative, resolve } from "node:path";

const ENGINES = {
  bambu: { name: "Bambu Studio", submodule: "references/BambuStudio", overrides: "libslic3r/bambustudio/libslic3r" },
  orca: { name: "OrcaSlicer", submodule: "references/OrcaSlicer", overrides: "libslic3r/orcaslicer/libslic3r" },
  snapmaker: { name: "Snapmaker Orca", submodule: "references/SnapmakerOrca", overrides: "libslic3r/snapmaker/libslic3r" },
} as const;
type EngineKey = keyof typeof ENGINES;

/// The directory of every engine's repository that holds libslic3r.
const SUBTREE = "src/libslic3r";
const ROOT = resolve(import.meta.dir, "../..");
const CACHE = join(ROOT, "target", "engine-sources");

function fail(message: string): never {
  console.error(`libslic3r_diff: ${message}`);
  process.exit(1);
}

let other: EngineKey | undefined;
let withOverrides = false;
let outArgument: string | undefined;
const args = process.argv.slice(2);
for (let i = 0; i < args.length; i++) {
  if (args[i] === "--with-overrides") withOverrides = true;
  else if (args[i] === "--out" && args[i + 1]) outArgument = args[++i];
  else if ((args[i] === "orca" || args[i] === "snapmaker") && !other) other = args[i] as EngineKey;
  else fail(`"${args[i]}" is not understood. Usage: libslic3r_diff.ts <orca|snapmaker> [--with-overrides] [--out <file>]`);
}
if (!other) {
  fail("name the engine to compare with Bambu Studio: orca or snapmaker");
}
const out = outArgument ? resolve(outArgument) : join(ROOT, "crates", `libslic3r-${other}`, "libslic3r.diff");

/// The commit this repository pins for a reference, and where it is published.
async function pinOf(key: EngineKey): Promise<{ sha: string; url: string }> {
  const path = ENGINES[key].submodule;
  const sha = (await $`git -C ${ROOT} rev-parse :${path}`.text()).trim();
  const url = (await $`git -C ${ROOT} config -f .gitmodules --get submodule.${path}.url`.text()).trim();
  return { sha, url };
}

async function hasCommit(repository: string, sha: string): Promise<boolean> {
  // Without its own .git a directory answers for the repository around it.
  if (!existsSync(join(repository, ".git"))) return false;
  return (await $`git -C ${repository} cat-file -e ${sha}^{commit}`.nothrow().quiet()).exitCode === 0;
}

/// The object directory that holds a reference's pinned commit and every file of its libslic3r.
async function objectsOf(key: EngineKey, sha: string, url: string): Promise<string> {
  let repository = join(ROOT, ENGINES[key].submodule);
  if (!(await hasCommit(repository, sha))) {
    repository = join(CACHE, basename(ENGINES[key].submodule));
    if (!(await hasCommit(repository, sha))) {
      console.error(`fetching ${ENGINES[key].name} ${sha.slice(0, 12)} (${SUBTREE} only) from ${url}`);
      await mkdir(repository, { recursive: true });
      await $`git init --quiet ${repository}`;
      await $`git -C ${repository} config remote.origin.url ${url}`;
      await $`git -C ${repository} sparse-checkout set --cone ${SUBTREE}`;
      await $`git -C ${repository} fetch --quiet --depth 1 --filter=blob:none --no-tags origin ${sha}`;
    }
    // The checkout is what downloads the files of the one directory, in one request.
    await $`git -C ${repository} checkout --quiet --detach ${sha}`;
  }
  const objects = (await $`git -C ${repository} rev-parse --git-path objects`.text()).trim();
  return resolve(repository, objects);
}

const pins = { bambu: await pinOf("bambu"), [other]: await pinOf(other) } as Record<EngineKey, { sha: string; url: string }>;
const stores = [await objectsOf("bambu", pins.bambu.sha, pins.bambu.url), await objectsOf(other, pins[other].sha, pins[other].url)];

// An empty repository that reads both references' objects: the comparison is run in it, so no
// file is copied and neither reference's settings take part.
const scratch = join(CACHE, "diff");
await rm(scratch, { recursive: true, force: true });
await mkdir(CACHE, { recursive: true });
await $`git init --quiet ${scratch}`;
const env = {
  ...process.env,
  GIT_DIR: join(scratch, ".git"),
  GIT_WORK_TREE: scratch,
  GIT_ALTERNATE_OBJECT_DIRECTORIES: stores.join(delimiter),
  GIT_CONFIG_GLOBAL: devNull,
  GIT_CONFIG_NOSYSTEM: "1",
};

/// A reference's libslic3r with this repository's override files in place of its own.
async function treeWithOverrides(key: EngineKey): Promise<string> {
  const layer = ENGINES[key].overrides;
  const index = { ...env, GIT_INDEX_FILE: join(scratch, `index-${key}`) };
  await $`git read-tree --prefix=${SUBTREE}/ ${pins[key].sha}:${SUBTREE}`.env(index);
  const files = (await $`git -C ${ROOT} ls-files -z -- ${layer}`.text()).split("\0").filter(Boolean);
  for (const file of files) {
    const blob = (await $`git hash-object -w --no-filters ${join(ROOT, file)}`.env(index).text()).trim();
    const path = `${SUBTREE}/${relative(layer, file).split("\\").join("/")}`;
    await $`git update-index --add --cacheinfo ${`100644,${blob},${path}`}`.env(index);
  }
  return (await $`git write-tree`.env(index).text()).trim();
}

const from = withOverrides ? await treeWithOverrides("bambu") : pins.bambu.sha;
const to = withOverrides ? await treeWithOverrides(other) : pins[other].sha;

// The same text on every machine: renames found whatever their number, git's own prefixes.
const options = ["--no-color", "--no-ext-diff", "--no-textconv", "-M", "-l0", "--src-prefix=a/", "--dst-prefix=b/"];
const diff = await $`git --no-pager diff ${options} ${from} ${to} -- ${SUBTREE}`.env(env).quiet().nothrow();
if (diff.exitCode !== 0) {
  fail(`git diff failed:\n${diff.stderr.toString()}`);
}
const status = (await $`git --no-pager diff --name-status -M -l0 ${from} ${to} -- ${SUBTREE}`.env(env).text()).split("\n").filter(Boolean);
const shortstat = (await $`git --no-pager diff --shortstat -M -l0 ${from} ${to} -- ${SUBTREE}`.env(env).text()).trim();
await rm(scratch, { recursive: true, force: true });

const header = [
  `libslic3r: ${ENGINES.bambu.name} ${pins.bambu.sha} -> ${ENGINES[other].name} ${pins[other].sha}`,
  `${SUBTREE} of each repository at the commit references/ pins` +
    (withOverrides ? ", with the files of this repository's override layer in place of the references' own." : "."),
  `Written by scripts/parity/libslic3r_diff.ts (\`bun run diff\` in crates/libslic3r-${other}). Do not edit.`,
  "",
  "",
].join("\n");
await Bun.write(out, new Blob([header, diff.stdout]));

const count = (letter: string) => status.filter((line) => line.startsWith(letter)).length;
console.log(`${out.startsWith(ROOT) ? relative(ROOT, out) : out}: ${(header.length + diff.stdout.length).toLocaleString("en-US")} bytes`);
console.log(`${ENGINES.bambu.name} ${pins.bambu.sha.slice(0, 7)} -> ${ENGINES[other].name} ${pins[other].sha.slice(0, 7)}: ${shortstat}`);
console.log(`modified ${count("M")}, added ${count("A")}, deleted ${count("D")}, renamed ${count("R")}`);
