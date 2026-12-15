# tracera-mcp-datasheets

A Context7-style **Datasheet MCP server** for Tracera. It gives PCB agents (frontier models and small local
models alike) **verified** pinouts, abs-max ratings and datasheet excerpts in compact (~300–900 token) cards,
instead of letting them hallucinate `pins(...)`.

- **No API keys.** Data comes from the JLCPCB/LCSC catalog (via `jlcsearch.tscircuit.com` and LCSC's public product
  endpoint), EasyEDA v6 symbols/footprints, local KiCad symbols, and the datasheet PDF itself.
- **Pin tables are never guessed.** They come from the official EasyEDA symbol or the KiCad `.kicad_sym` file, and are
  cross-checked against the footprint pads. If no symbol exists, the card says so and shows no pins.
- **Cache-first and offline-capable.** Everything is cached locally. `TRACERA_OFFLINE=1` serves from the cache, local
  KiCad symbols and bundled fixtures only.
- **Zero Rust changes and zero npm dependencies** (Bun built-ins only). The `tracera` binary is untouched.

## Tools

| Tool | Input | Returns |
|---|---|---|
| `resolve_part` | `{ query, package_hint?, limit? }`: MPN (`TPS5430DDAR`), LCSC code (`C9864`), or a functional query (`24V to 5V 3A buck SOIC-8`) | A ranked list: `part_id` (`lcsc:C9864` / `kicad:<lib>:<sym>`), MPN, package, manufacturer, JLC basic/extended, stock, price, `datasheet:yes/no` |
| `query_datasheet` | `{ part_id, topic?, max_tokens?=900 (cap 2000), datasheet_url? }`. Topics: `summary`, `pinout`, `abs_max`, `typical_app`, `equations`, `strapping`, `layout`, or free text | A card (layout below) |
| `cache_for_tracera` | `{ lcsc_id, cache_dir? }` (`cache_dir` must be absolute) | Writes the validated EasyEDA footprint, with the exact symbol pin names as `pin_aliases`, to `<cache>/lcsc/<C>.json`. Returns the footprint name, pad count, aliases, any pins left unaliased, and the Tracera line `U1 = part("lcsc:Cxxxx")` |

A `query_datasheet` card contains, in order:
1. **Header:** MPN, LCSC code, package, manufacturer, datasheet URL and cache status.
2. **Verified pin table:** `1=BOOT, 2=NC, …`, plus the **NC** list and the **Power/GND** pins (including the exposed pad).
3. **Datasheet excerpts:** verbatim sections cited by page (`[p.4]`), ranked by BM25 with hardware synonym expansion
   (English + Chinese, because LCSC often serves CN datasheets), followed by the top-scoring individual "key lines".
4. **Tracera snippet:** a ready-to-paste `U1 = part("lcsc:C9864") | pins(...) | nc([...]) | mpn("…") | lcsc("…")`.

Example (`TPS5430DDAR`, `topic="abs_max"`, trimmed):

```
# TPS5430DDAR — abs_max
LCSC: C9864 (Basic Part) · package: SOIC-8-EP · EasyEDA fp: ESOP-8_L4.9-W3.9-P1.27-LS6.0-TL-EP
datasheet: https://datasheet.lcsc.com/…?productCode=C9864 (hit, 35 pages, pdftotext)
## Pins (verified: EasyEDA symbol, 9 pins / 9 pads)
1=BOOT, 2=NC, 3=NC, 4=VSENSE, 5=ENA, 6=GND, 7=VIN, 8=PH, 9=PowerPAD
NC: 2, 3
Power/GND: GND=6, VIN=7 · exposed pad: PowerPAD=9 (connect per datasheet, usually GND)
## Datasheet excerpts: abs_max (verbatim, page-cited)
[p.4] 6.1 Absolute Maximum Ratings
VIN  –0.3  40 (3)
…
ENA  –0.3  7
…
## Tracera
U1 = part("lcsc:C9864") | pins(1="BOOT", 4="VSENSE", 5="ENA", 6="GND", 7="VIN", 8="PH", 9="PowerPAD") | nc(["2", "3"]) | mpn("TPS5430DDAR") | lcsc("C9864")
```

## Run

```sh
bun run plugins/tracera-mcp-datasheets/src/index.ts   # MCP stdio server (protocol 2024-11-05)
cd plugins/tracera-mcp-datasheets
bun test                                               # offline unit + protocol tests
bun run scripts/smoke-live.ts                          # opt-in LIVE checks (network)
```

The package also declares a `bin` entry (`tracera-mcp-datasheets`) and the scripts `start`, `test` and `smoke`.

## MCP client configuration

Replace `/ABS/PATH/tracera` with your checkout path. GUI apps may not inherit your shell `PATH`; in that case use the
absolute path to `bun` (`which bun`, e.g. `~/.bun/bin/bun`).

### Claude Code

```sh
claude mcp add tracera-datasheets -- bun run /ABS/PATH/tracera/plugins/tracera-mcp-datasheets/src/index.ts
```

Or commit a project-scoped `.mcp.json` at the repo root:

```json
{
  "mcpServers": {
    "tracera-datasheets": {
      "command": "bun",
      "args": ["run", "plugins/tracera-mcp-datasheets/src/index.ts"],
      "env": {}
    }
  }
}
```

### Claude Desktop

`~/Library/Application Support/Claude/claude_desktop_config.json` (macOS),
`%APPDATA%\Claude\claude_desktop_config.json` (Windows), or `~/.config/Claude/claude_desktop_config.json` (Linux):

```json
{
  "mcpServers": {
    "tracera-datasheets": {
      "command": "/home/YOU/.bun/bin/bun",
      "args": ["run", "/ABS/PATH/tracera/plugins/tracera-mcp-datasheets/src/index.ts"],
      "env": {}
    }
  }
}
```

### Antigravity

`~/.gemini/antigravity/mcp_config.json` (Agent panel → … → MCP Servers → Manage → View raw config):

```json
{
  "mcpServers": {
    "tracera-datasheets": {
      "command": "/home/YOU/.bun/bin/bun",
      "args": ["run", "/ABS/PATH/tracera/plugins/tracera-mcp-datasheets/src/index.ts"],
      "env": {}
    }
  }
}
```

Optional `env` keys: `TRACERA_OFFLINE`, `TRACERA_DATASHEET_CACHE`, `TRACERA_CACHE_DIR`, `KICAD_SYMBOL_DIR` (see
Configuration below).

## System-prompt snippet for PCB agents

```text
Before writing pins(...), nc(...) or part(...) for ANY IC/module, call resolve_part, then query_datasheet(part_id, topic="pinout").
Copy pin numbers/names ONLY from the "Verified pin table" (never from memory); list every NC pin in nc([...]).
Before choosing rail voltages or the EN/strapping wiring, call query_datasheet with topic="abs_max" / "strapping" / "typical_app" and cite the [p.N] excerpt.
Before using part("lcsc:Cxxxx"), call cache_for_tracera(lcsc_id="Cxxxx"); if a tool returns no verified data, say so instead of guessing.
```

## Configuration

| Env var | Effect |
|---|---|
| `TRACERA_OFFLINE=1` | No network and no DNS lookups, including for a `datasheet_url` override. Data comes from the cache, local KiCad symbols and the bundled `fixtures/` only. |
| `TRACERA_DATASHEET_CACHE` | Datasheet cache root. Default: `$TRACERA_CACHE_DIR/datasheets`, else `~/.cache/tracera/datasheets`. |
| `TRACERA_CACHE_DIR` | Target for `cache_for_tracera` when no `cache_dir` is passed. |
| `KICAD_SYMBOL_DIR` (also `KICAD{7,8,9}_SYMBOL_DIR`) | KiCad symbol libraries to index. `/usr/share/kicad/symbols` and `/usr/local/share/kicad/symbols` are auto-detected. |
| `TRACERA_NO_PDFTOTEXT=1` | Force the built-in JS PDF text fallback, even if `pdftotext` is installed. |

**Where `cache_for_tracera` writes.** Tracera's plugin host (`crates/tracera-mcp/src/plugins.rs`) clears the plugin
environment and sets its own `TRACERA_CACHE_DIR` for the `parts` plugin. With no `cache_dir` and no
`TRACERA_CACHE_DIR`, `cache_for_tracera` writes to the same place, which is the only one `part("lcsc:…")` reads during
`tracera eval --plugin-dir ./plugins --allow-plugins parts`:

| Platform | Default location |
|---|---|
| Linux / macOS | `$XDG_CACHE_HOME/tracera/plugins/parts/lcsc/<C>.json` if `XDG_CACHE_HOME` is absolute, else `~/.cache/tracera/plugins/parts/lcsc/<C>.json` |
| Windows | `%LOCALAPPDATA%\tracera\plugins\parts\lcsc\<C>.json` |

If you write anywhere else, the tool warns you. If neither `HOME` nor `LOCALAPPDATA` is set, the host uses a
per-process temp dir; `cache_for_tracera` then requires an explicit `cache_dir`.

**Pin aliases.** Alias keys are the exact symbol pin names, so `CK` and `CK#` stay separate pins (reference the second
as `U1["CK#"]`). Pins with the same name in the symbol (GND 1/40/41, VOUT 2/4) are merged on purpose and listed in the
output. A pin is not aliased if its name is NC, equals its own number, or equals *another* pad's id (e.g. a pin named
`3` on pad 7). Tracera resolves aliases before pad ids, so such an alias would hijack `nc("3")`. Unaliased pins are
listed with a reason; reference them by pad number. The card's `pins(...)` snippet applies the same rules, and also
leaves out pads whose ids Tracera can't parse as `pins()` keys (anything other than an integer or an identifier, such as
`1A`).

A bare MPN is accepted as a `part_id` only when it exactly matches a catalog MPN. Otherwise `query_datasheet` returns
an error that lists the candidates.

Equation excerpts are verbatim `pdftotext` output, which can garble math glyphs. Re-derive any formula from the cited
page before using it.

Pin names that start with a digit (`3V3`) must be referenced as `U1["3V3"]`, not `U1.3V3`.

Cache layout (all writes are atomic: tmp file + rename, mode `0600`):

```
<datasheets>/search/q-<sha>.json      jlcsearch responses
<datasheets>/easyeda/C<id>.json       EasyEDA v6 component JSON
<datasheets>/lcsc/C<id>.json          trimmed LCSC product detail (pdfUrl, stock, price)
<datasheets>/pdf/ds-<sha>.pdf         datasheet PDF (≤ 15 MB)
<datasheets>/pdf/ds-<sha>.pages.json  extracted page text (pdftotext -layout, split on \f)
<datasheets>/kicad/index-<sha>.json   KiCad symbol index (keyed by file sizes/mtimes)
```

## Security guardrails

- **Fetch restrictions.** HTTPS only, default port only, no URL credentials.
- **SSRF protection.** Every hostname is DNS-resolved, and *all* of its addresses must be public unicast. Blocked:
  loopback, RFC 1918, CGNAT, link-local (including `169.254.169.254`), ULA, multicast, IPv4-mapped/NAT64/6to4
  embeddings of those.
- **Redirects.** Followed manually (at most 5), and each hop is re-validated.
- **Known gap: DNS rebinding.** Addresses are checked with a lookup *before* `fetch()`, which resolves again on its
  own. A hostile DNS server could therefore answer differently in between. Connection-level IP pinning isn't available
  through Bun's `fetch`.
- **Timeouts and size limits.** 5 s per DNS lookup, 10 s per API request and 20 s per PDF. A 15 MB PDF cap is
  enforced while streaming; `Content-Length` is not trusted. A download must contain the `%PDF-` header within its
  first 1 KB (the PDF spec allows leading bytes).
- **Hostile PDFs.** The PDF is attacker-controllable (a catalog link or `datasheet_url`), so extraction is bounded:
  - `pdftotext` runs with a 30 s timeout and its output is read with a byte cap;
  - the JS fallback uses linear-time scanning and lexing (no backtracking regex on PDF bytes);
  - each decompressed stream is capped at 8 MB, with 64 MB in total per document, so zip bombs are skipped;
  - extracted text is capped at 24 MB and 2000 pages.

  Concurrent requests for the same uncached PDF share a single download.
- **Cache paths.** Cache keys are strictly validated (`/^C\d{1,12}$/`, safe single path components, SHA-256 names), and
  `safeJoin` rejects any escape from the cache root. Writes refuse a symlinked target file and any symlinked directory
  below the cache root. For `cache_for_tracera`, the `cache_dir` itself must not be a symlink either, matching the
  Rust host's own check on its parts dir.
- **stdout is reserved for JSON-RPC.** All logs go to stderr, and `console.log` is redirected to stderr at startup.

## Data sources and attribution

Symbol and footprint data come from the **JLCEDA/EasyEDA Official Library** (https://easyeda.com, https://lceda.cn).
Their library notice asks AI tools to attribute it, so every card and cache entry names that source. Datasheet
excerpts are quoted verbatim from the manufacturer PDF, with page numbers.

## Tests

`bun test` runs fully offline, with the network stubbed to throw. It covers:
- recorded EasyEDA, LCSC and jlcsearch fixtures;
- synthetic multi-page datasheet text (`test/data/`);
- BM25 topic retrieval, including Chinese synonyms;
- token-budget truncation (150 to 2000 tokens, plus the clamp), checked against an independent bound that counts
  every non-ASCII character as a full token, including Korean and Japanese pages;
- SSRF, redirect, size-cap, timeout, path-traversal and symlink rejection;
- `TRACERA_OFFLINE=1` mode;
- the JS PDF fallback on generated PDFs;
- the KiCad index;
- regression tests for each adversarial-review finding (`test/review-regressions.test.ts`). These include alias
  shadowing and snippet syntax, which are run through the real `tracera` binary when it is built.
- `cache_for_tracera`, resolved through the real `tracera-plugin-parts` resolver;
- an MCP stdio subprocess handshake (`initialize` → `notifications/initialized` → `tools/list` → `tools/call`) that
  asserts every stdout line is JSON-RPC.
