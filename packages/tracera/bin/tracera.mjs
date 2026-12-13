#!/usr/bin/env node
// Zero-dependency launcher for Tracera's precompiled native Rust binary (~1.8 MB).
// Works with `bunx tracera`, `npx tracera`, and direct execution in Bun or Node.

import { spawnSync } from "node:child_process";
import { existsSync, realpathSync } from "node:fs";
import { createRequire } from "node:module";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";

const PLATFORMS = {
  "linux:x64": { pkg: "@tracera/linux-x64", dir: "tracera-linux-x64", bin: "tracera" },
  "linux:arm64": { pkg: "@tracera/linux-arm64", dir: "tracera-linux-arm64", bin: "tracera" },
  "darwin:arm64": { pkg: "@tracera/darwin-arm64", dir: "tracera-darwin-arm64", bin: "tracera" },
  "darwin:x64": { pkg: "@tracera/darwin-x64", dir: "tracera-darwin-x64", bin: "tracera" },
  "win32:x64": { pkg: "@tracera/win32-x64", dir: "tracera-win32-x64", bin: "tracera.exe" },
};

export function resolveTraceraBinary() {
  if (process.env.TRACERA_BINARY) {
    return process.env.TRACERA_BINARY;
  }
  const key = `${process.platform}:${process.arch}`;
  const info = PLATFORMS[key];
  if (!info) {
    throw new Error(
      `Unsupported platform ${key}. Build from source with \`cargo build --release\` and set TRACERA_BINARY.`
    );
  }

  const here = dirname(fileURLToPath(import.meta.url));
  // 1. Local & hoisted node_modules (fast fs check without triggering Bun auto-install!)
  const nmCandidate = resolve(here, "..", "node_modules", info.pkg, "bin", info.bin);
  if (existsSync(nmCandidate)) return nmCandidate;
  const parentNmCandidate = resolve(here, "..", "..", info.pkg, "bin", info.bin);
  if (existsSync(parentNmCandidate)) return parentNmCandidate;

  // 2. Monorepo staged platform package (packages/tracera-<os>-<arch>/bin/tracera)
  const staged = resolve(here, "..", "..", info.dir, "bin", info.bin);
  if (existsSync(staged)) return staged;

  // 3. Local Cargo release build (target/release/tracera)
  const devBin = resolve(here, "..", "..", "..", "target", "release", info.bin);
  if (existsSync(devBin)) return devBin;

  // 4. Fallback Node/Bun module resolution (e.g. hoisted node_modules in global/npx installs)
  try {
    const req = createRequire(import.meta.url);
    const pkgJson = req.resolve(`${info.pkg}/package.json`);
    const candidate = join(dirname(pkgJson), "bin", info.bin);
    if (existsSync(candidate)) return candidate;
  } catch {
    // fall through
  }

  throw new Error(
    `Could not locate precompiled Tracera binary for ${key}. Run \`bun run stage\` or \`cargo build --release\`.`
  );
}

// Execute CLI only when invoked directly as a script (resolving npm/npx symlinks & Windows case)
function isExecutedDirectly() {
  if (typeof Bun !== "undefined") {
    return Boolean(import.meta.main);
  }
  if (!process.argv[1]) return false;
  try {
    let argPath = realpathSync(process.argv[1]);
    let selfPath = realpathSync(fileURLToPath(import.meta.url));
    if (process.platform === "win32") {
      argPath = argPath.toLowerCase();
      selfPath = selfPath.toLowerCase();
    }
    return argPath === selfPath;
  } catch {
    return false;
  }
}

const isMain = isExecutedDirectly();

if (isMain) {
  let binPath;
  try {
    binPath = resolveTraceraBinary();
  } catch (err) {
    console.error(`ERR_EVAL | ${err instanceof Error ? err.message : String(err)}`);
    process.exit(1);
  }
  const res = spawnSync(binPath, process.argv.slice(2), { stdio: "inherit" });
  if (res.error) {
    console.error(`ERR_EVAL | failed to launch ${binPath}: ${res.error.message}`);
    process.exit(1);
  }
  process.exit(res.status ?? 1);
}
