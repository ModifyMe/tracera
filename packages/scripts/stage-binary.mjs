#!/usr/bin/env bun
// Stages the compiled Rust release binary into the matching `@tracera/<os>-<arch>` npm package
// and writes clean platform package.json manifests for zero-install `bunx tracera` / `npx tracera`.

import {
  chmodSync,
  copyFileSync,
  existsSync,
  mkdirSync,
  readFileSync,
  statSync,
  writeFileSync,
} from "node:fs";
import { dirname, resolve } from "node:path";
import { fileURLToPath } from "node:url";

const root = resolve(dirname(fileURLToPath(import.meta.url)), "..", "..");
const rootPkg = JSON.parse(
  readFileSync(resolve(root, "packages", "tracera", "package.json"), "utf8")
);
const VERSION = rootPkg.version;
if (!VERSION || typeof VERSION !== "string") {
  throw new Error("Missing version in packages/tracera/package.json");
}

const PLATFORMS = [
  { os: "linux", cpu: "x64", dir: "tracera-linux-x64", bin: "tracera" },
  { os: "linux", cpu: "arm64", dir: "tracera-linux-arm64", bin: "tracera" },
  { os: "darwin", cpu: "arm64", dir: "tracera-darwin-arm64", bin: "tracera" },
  { os: "darwin", cpu: "x64", dir: "tracera-darwin-x64", bin: "tracera" },
  { os: "win32", cpu: "x64", dir: "tracera-win32-x64", bin: "tracera.exe" },
];

const active = PLATFORMS.find((p) => p.os === process.platform && p.cpu === process.arch);

for (const p of PLATFORMS) {
  const pkgDir = resolve(root, "packages", p.dir);
  mkdirSync(resolve(pkgDir, "bin"), { recursive: true });
  const manifest = {
    name: `@tracera/${p.os}-${p.cpu}`,
    version: VERSION,
    description: `Precompiled native Tracera PCB engine binary for ${p.os}-${p.cpu}`,
    license: "MIT OR Apache-2.0",
    repository: {
      type: "git",
      url: "git+https://github.com/ModifyMe/tracera.git",
      directory: `packages/${p.dir}`,
    },
    homepage: "https://github.com/ModifyMe/tracera#readme",
    bugs: {
      url: "https://github.com/ModifyMe/tracera/issues",
    },
    os: [p.os],
    cpu: [p.cpu],
    files: ["bin/"],
    publishConfig: {
      access: "public",
    },
  };
  writeFileSync(resolve(pkgDir, "package.json"), JSON.stringify(manifest, null, 2) + "\n");
}

if (!active) {
  throw new Error(`Unsupported host platform ${process.platform}-${process.arch}`);
}

const srcBin = resolve(root, "target", "release", active.bin);
if (!existsSync(srcBin)) {
  throw new Error(`Release binary not found at ${srcBin}. Run \`cargo build --release\` first.`);
}

const dstBin = resolve(root, "packages", active.dir, "bin", active.bin);
copyFileSync(srcBin, dstBin);
if (active.os !== "win32") {
  chmodSync(dstBin, 0o755);
}

const sizeKb = (statSync(dstBin).size / 1024).toFixed(1);
console.log(`Staged ${active.bin} (${sizeKb} KB) -> packages/${active.dir}/bin/${active.bin}`);
