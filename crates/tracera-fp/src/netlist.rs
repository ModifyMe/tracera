//! Zero-dependency KiCad `.net` (Eeschema S-expression) netlist parser.
//!
//! Parses `(export (version ...) (components (comp ...)) (nets (net ...)))`
//! into deterministic Rust structs for DSL `import_netlist(src)` wiring.

use tracera_core::CoreError;

use crate::kicad_mod::{find_child, parse_sexpr, SExpr};

/// Component metadata entry extracted from `(components (comp ...))`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NetlistComponent {
    pub refdes: String,
    pub value: String,
    pub footprint: String,
    pub lcsc: Option<String>,
    pub mpn: Option<String>,
    pub dnp: bool,
}

/// Pin connection node extracted from `(net ... (node ...))`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NetlistNode {
    pub refdes: String,
    pub pin: String,
    pub pinfunction: Option<String>,
    pub pintype: Option<String>,
}

/// Net entry extracted from `(nets (net ...))`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NetlistNet {
    pub code: i64,
    pub name: String,
    pub nodes: Vec<NetlistNode>,
}

/// Parsed KiCad S-expression netlist (`.net`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KicadNetlist {
    pub version: String,
    pub components: Vec<NetlistComponent>,
    pub nets: Vec<NetlistNet>,
}

/// Parse a KiCad Eeschema `.net` S-expression netlist string.
pub fn parse_kicad_netlist(src: &str) -> Result<KicadNetlist, CoreError> {
    let root = parse_sexpr(src)
        .map_err(|e| CoreError::new(e.msg.replacen("kicad_mod:", "kicad_net:", 1)))?;
    let items = root
        .as_list()
        .ok_or_else(|| CoreError::from_str("kicad_net: root must be an S-expression list"))?;
    let head = items
        .first()
        .and_then(|e| e.as_atom())
        .ok_or_else(|| CoreError::from_str("kicad_net: empty root expression"))?;
    if head != "export" {
        return Err(CoreError::fmt(format_args!(
            "kicad_net: expected (export ...), found ({} ...)",
            head
        )));
    }

    let version = find_child(items, "version")
        .and_then(|v| v.get(1))
        .and_then(|e| e.as_atom())
        .unwrap_or("")
        .to_string();

    let mut components = Vec::new();
    if let Some(comps_node) = find_child(items, "components") {
        for item in &comps_node[1..] {
            let Some(cnode) = item.as_list() else {
                continue;
            };
            if cnode.first().and_then(|e| e.as_atom()) != Some("comp") {
                continue;
            }
            let refdes = child_atom(cnode, "ref").unwrap_or("").to_string();
            if refdes.is_empty() {
                continue;
            }
            let value = child_atom(cnode, "value").unwrap_or("").to_string();
            let footprint = child_atom(cnode, "footprint").unwrap_or("").to_string();
            let mut lcsc: Option<String> = None;
            let mut mpn: Option<String> = None;
            let mut dnp = false;

            if let Some(fields) = find_child(cnode, "fields") {
                for f in &fields[1..] {
                    let Some(fnode) = f.as_list() else {
                        continue;
                    };
                    if fnode.first().and_then(|e| e.as_atom()) != Some("field") {
                        continue;
                    }
                    let fname = child_atom(fnode, "name").unwrap_or("");
                    // KiCad `.net` field value is the trailing atom after `(name "...")`
                    let fval = fnode
                        .iter()
                        .skip(1)
                        .filter_map(|e| e.as_atom())
                        .next_back()
                        .unwrap_or("");
                    assign_comp_field(fname, fval, &mut lcsc, &mut mpn, &mut dnp);
                }
            }
            for child in &cnode[1..] {
                let Some(sub) = child.as_list() else {
                    continue;
                };
                match sub.first().and_then(|e| e.as_atom()) {
                    Some("property") => {
                        let pname = child_atom(sub, "name").unwrap_or("");
                        let pval = child_atom(sub, "value").unwrap_or("");
                        assign_comp_field(pname, pval, &mut lcsc, &mut mpn, &mut dnp);
                    }
                    Some("dnp")
                        if sub
                            .get(1)
                            .and_then(|e| e.as_atom())
                            .is_none_or(|a| {
                                !matches!(a.to_ascii_lowercase().as_str(), "no" | "false" | "0")
                            }) =>
                    {
                        dnp = true;
                    }
                    _ => {}
                }
            }

            components.push(NetlistComponent {
                refdes,
                value,
                footprint,
                lcsc,
                mpn,
                dnp,
            });
        }
    }

    let mut nets = Vec::new();
    if let Some(nets_node) = find_child(items, "nets") {
        for item in &nets_node[1..] {
            let Some(nnode) = item.as_list() else {
                continue;
            };
            if nnode.first().and_then(|e| e.as_atom()) != Some("net") {
                continue;
            }
            let code = child_atom(nnode, "code")
                .and_then(|s| s.parse::<i64>().ok())
                .unwrap_or(0);
            let name = child_atom(nnode, "name").unwrap_or("").to_string();
            if name.is_empty() {
                continue;
            }
            let mut nodes = Vec::new();
            for child in &nnode[1..] {
                let Some(sub) = child.as_list() else {
                    continue;
                };
                if sub.first().and_then(|e| e.as_atom()) != Some("node") {
                    continue;
                }
                let refdes = child_atom(sub, "ref").unwrap_or("").to_string();
                let pin = child_atom(sub, "pin").unwrap_or("").to_string();
                if refdes.is_empty() || pin.is_empty() {
                    continue;
                }
                let pinfunction = child_atom(sub, "pinfunction")
                    .filter(|s| !s.is_empty())
                    .map(String::from);
                let pintype = child_atom(sub, "pintype")
                    .filter(|s| !s.is_empty())
                    .map(String::from);
                nodes.push(NetlistNode {
                    refdes,
                    pin,
                    pinfunction,
                    pintype,
                });
            }
            nets.push(NetlistNet { code, name, nodes });
        }
    }

    Ok(KicadNetlist {
        version,
        components,
        nets,
    })
}

fn child_atom<'a>(list: &'a [SExpr], tag: &str) -> Option<&'a str> {
    find_child(list, tag)?.get(1)?.as_atom()
}

fn assign_comp_field(
    name: &str,
    val: &str,
    lcsc: &mut Option<String>,
    mpn: &mut Option<String>,
    dnp: &mut bool,
) {
    let lower = name.to_ascii_lowercase();
    if lower == "lcsc" || lower == "lcsc#" || lower == "lcsc part" || lower == "lcsc_part" {
        if !val.is_empty() && lcsc.is_none() {
            *lcsc = Some(val.to_string());
        }
    } else if lower == "mpn" || lower == "mfr_part" || lower == "manufacturer part number" {
        if !val.is_empty() && mpn.is_none() {
            *mpn = Some(val.to_string());
        }
    } else if lower == "dnp" || lower == "do not populate" {
        let v = val.trim().to_ascii_lowercase();
        if matches!(v.as_str(), "1" | "true" | "yes" | "dnp") {
            *dnp = true;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_netlist_dnp_empty_and_explicit_no() {
        let src = r#"(export (version "E")
          (components
            (comp (ref "R1") (value "10k") (fields (field (name "DNP"))))
            (comp (ref "R2") (value "10k") (property (name "DNP") (value "")))
            (comp (ref "R3") (value "10k") (dnp no))
            (comp (ref "R4") (value "10k") (dnp))
            (comp (ref "R5") (value "10k") (fields (field (name "DNP") "yes")))
          )
          (nets)
        )"#;
        let nl = parse_kicad_netlist(src).unwrap();
        let by_ref = |r: &str| nl.components.iter().find(|c| c.refdes == r).unwrap().dnp;
        assert!(!by_ref("R1"), "empty DNP field must not mark component DNP");
        assert!(!by_ref("R2"), "empty DNP property must not mark component DNP");
        assert!(!by_ref("R3"), "(dnp no) must not mark component DNP");
        assert!(by_ref("R4"), "bare (dnp) must mark component DNP");
        assert!(by_ref("R5"), "DNP=yes must mark component DNP");
    }
}
