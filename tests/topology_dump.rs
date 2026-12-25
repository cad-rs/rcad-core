//! The neutral topology JSON dump: schema anchors over the OCCT arm (the
//! analytic bodies whose answers are exact) and the honest empty graph of
//! the soup arm. The env-gated TKSTEP dumper oracle lives in
//! `rcad-io-step/tests/topology_dump_oracle.rs` (it needs the STEP export
//! door, which is outside rcad-core).

use rcad_core::{Body, BoolOp};

/// The schema the diff tool consumes (`tools/step-topo-diff` TopoJson,
/// serde-required keys only). Deserializing the dump through this shape is
/// the key-completeness proof.
#[derive(Debug, serde::Deserialize)]
struct TopoJson {
    #[allow(dead_code)]
    file: String,
    summary: Summary,
    solids: Vec<SolidJson>,
    shells: Vec<ShellJson>,
    faces: Vec<FaceJson>,
    edges: Vec<EdgeJson>,
    vertices: Vec<VertJson>,
}

#[derive(Debug, serde::Deserialize)]
struct Summary {
    manifold_solids: usize,
    closed_shells: usize,
    open_shells: usize,
    faces: usize,
    edges: usize,
    vertices: usize,
    surface_types: std::collections::BTreeMap<String, usize>,
}

#[derive(Debug, serde::Deserialize)]
struct SolidJson {
    #[allow(dead_code)]
    id: usize,
    #[allow(dead_code)]
    shells: Vec<usize>,
}

#[derive(Debug, serde::Deserialize)]
struct ShellJson {
    #[serde(rename = "type")]
    #[allow(dead_code)]
    shell_type: String,
    #[allow(dead_code)]
    solid_id: isize,
    #[allow(dead_code)]
    faces: Vec<usize>,
}

#[derive(Debug, serde::Deserialize)]
struct FaceJson {
    #[allow(dead_code)]
    id: usize,
    #[allow(dead_code)]
    surface_type: String,
    #[allow(dead_code)]
    shell_id: isize,
    #[allow(dead_code)]
    edges: Vec<usize>,
    #[allow(dead_code)]
    vertices: Vec<usize>,
}

#[derive(Debug, serde::Deserialize)]
struct EdgeJson {
    #[allow(dead_code)]
    id: usize,
    #[allow(dead_code)]
    v_start: isize,
    #[allow(dead_code)]
    v_end: isize,
    #[allow(dead_code)]
    faces: Vec<usize>,
    #[serde(default)]
    periodic: bool,
    #[serde(default)]
    period: f64,
    #[serde(default)]
    range: [f64; 2],
}

#[derive(Debug, serde::Deserialize)]
struct VertJson {
    #[allow(dead_code)]
    id: usize,
    #[allow(dead_code)]
    point: [f64; 3],
    #[allow(dead_code)]
    faces: Vec<usize>,
    #[allow(dead_code)]
    edges: Vec<usize>,
}

fn parse(body: &Body) -> TopoJson {
    serde_json::from_str(&body.dump_topology_json()).expect("the dump parses")
}

/// The box10 anchors: one solid, one closed shell, 6 planes, 12 lines,
/// 8 corners at the [0, 10]^3 grid, every edge shared by exactly two faces
/// (after the close-out dedup), every corner touched by 3 faces and 3
/// edges — and the diff-tool schema accepts the document.
#[test]
fn box10_dump_matches_the_audit_schema() {
    let b = Body::box_solid(10.0, 10.0, 10.0).unwrap();
    let dump = parse(&b);
    assert_eq!(dump.summary.manifold_solids, 1);
    assert_eq!(dump.summary.closed_shells, 1);
    assert_eq!(dump.summary.open_shells, 0);
    assert_eq!(dump.summary.faces, 6);
    assert_eq!(dump.summary.edges, 12);
    assert_eq!(dump.summary.vertices, 8);
    assert_eq!(
        dump.summary.surface_types.get("PLANE"),
        Some(&6),
        "surface distribution {:#?}",
        dump.summary.surface_types
    );
    assert_eq!(dump.solids.len(), 1);
    assert_eq!(dump.solids[0].shells, vec![0]);
    assert_eq!(dump.shells.len(), 1);
    assert_eq!(dump.shells[0].shell_type, "CLOSED_SHELL");
    assert_eq!(dump.shells[0].solid_id, 0);
    assert_eq!(dump.shells[0].faces.len(), 6);
    for f in &dump.faces {
        assert_eq!(f.surface_type, "PLANE");
        assert_eq!(f.shell_id, 0);
        // The wire multiplicity of a box face is exactly four.
        assert_eq!(f.edges.len(), 4, "face edges {:?}", f.edges);
        assert_eq!(f.vertices.len(), 4);
    }
    for e in &dump.edges {
        assert!(e.v_start >= 0 && e.v_end >= 0 && e.v_start != e.v_end);
        assert_eq!(e.faces.len(), 2, "box edges are shared by two faces");
    }
    let mut corners: Vec<[u64; 3]> = Vec::new();
    for v in &dump.vertices {
        let grid = v.point.map(|c| (c * 1e9).round() as u64);
        assert!(grid.iter().all(|&c| c == 0 || c == 10_000_000_000));
        corners.push(grid);
        assert_eq!(v.faces.len(), 3, "a box corner meets three faces");
        assert_eq!(v.edges.len(), 3);
    }
    corners.sort();
    corners.dedup();
    assert_eq!(corners.len(), 8, "the eight distinct corners");
}

/// The seam multiplicity: the cylinder's lateral face lists its seam edge
/// twice (two wire occurrences — the "counting can lie" lesson), while the
/// close-out dedup leaves the edge's own face list at one entry; the two
/// cap circles are full circles with the 2*pi period.
#[test]
fn cylinder_dump_keeps_the_seam_multiplicity() {
    let c = Body::cylinder(
        glam::DVec3::ZERO,
        glam::DVec3::Z,
        glam::DVec3::X,
        5.0,
        10.0,
    )
    .unwrap();
    let dump = parse(&c);
    assert_eq!(dump.summary.faces, 3);
    assert_eq!(dump.summary.edges, 3);
    assert_eq!(dump.summary.vertices, 2);
    assert_eq!(
        dump.summary.surface_types.get("CYLINDRICAL_SURFACE"),
        Some(&1)
    );
    assert_eq!(dump.summary.surface_types.get("PLANE"), Some(&2));

    let lateral = dump
        .faces
        .iter()
        .find(|f| f.surface_type == "CYLINDRICAL_SURFACE")
        .expect("the lateral face");
    let mut counts = std::collections::BTreeMap::new();
    for &e in &lateral.edges {
        *counts.entry(e).or_insert(0usize) += 1;
    }
    let seam = counts
        .iter()
        .find(|(_, n)| **n == 2)
        .map(|(e, _v)| *e);
    assert!(
        seam.is_some(),
        "the lateral face lists one edge twice (the seam): {counts:?}"
    );
    assert_eq!(
        counts.values().sum::<usize>(),
        lateral.edges.len(),
        "one edge with multiplicity 2 + the two circle rims"
    );

    // The seam edge's own adjacency stays deduplicated at one face.
    let seam_edge = &dump.edges[seam.unwrap()];
    assert_eq!(seam_edge.faces, vec![lateral.id]);

    // The cap circles: periodic with the 2*pi period, and the range spans
    // exactly one period.
    let period_edges = dump.edges.iter().filter(|e| e.periodic).count();
    assert_eq!(period_edges, 2, "the two cap circles are periodic");
    for e in &dump.edges {
        if e.periodic {
            assert!(
                (e.period - std::f64::consts::TAU).abs() < 1e-9,
                "circle period {}",
                e.period
            );
            assert!((e.range[1] - e.range[0] - e.period).abs() < 1e-9);
        }
    }
}

/// A topology-less backend answers the honest empty graph — the same
/// contract the topology count doors honor.
#[test]
fn soup_dump_answers_the_honest_empty_graph() {
    let soup = Body::from_triangle_soup(
        &[
            glam::DVec3::ZERO,
            glam::DVec3::X,
            glam::DVec3::Y,
        ],
        &[[0, 1, 2]],
    )
    .unwrap();
    let dump = parse(&soup);
    assert_eq!(dump.summary.manifold_solids, 0);
    assert_eq!(dump.summary.faces, 0);
    assert_eq!(dump.summary.vertices, 0);
    assert!(dump.summary.surface_types.is_empty());
    assert!(dump.solids.is_empty() && dump.faces.is_empty() && dump.edges.is_empty());
}

/// The dihedral block on the box: every edge convex at exactly 90 degrees,
/// every length exactly 10 (the GCPnts anchor).
#[test]
fn box10_dihedral_block_is_convex_90() {
    let b = Body::box_solid(10.0, 10.0, 10.0).unwrap();
    let dump = parse(&b);
    assert_eq!(dump.edges.len(), 12);
    let doc: serde_json::Value =
        serde_json::from_str(&b.dump_topology_json()).unwrap();
    for e in doc["edges"].as_array().unwrap() {
        assert_eq!(e["class"], "convex", "box edge class {}", e["id"]);
        let deg = e["dihedral_deg"].as_f64().expect("dihedral value");
        assert!((deg - 90.0).abs() < 1e-6, "box dihedral {deg}");
        let len = e["length"].as_f64().expect("length value");
        assert!((len - 10.0).abs() < 1e-9, "box edge length {len}");
        // The midpoint sits on the edge: one coordinate is a face offset
        // (0/10), the pair spans the edge.
        let mid = e["midpoint"].as_array().unwrap();
        let coords: Vec<f64> = mid
            .iter()
            .map(|c| c.as_f64().unwrap())
            .collect();
        assert!(coords.iter().any(|c| (*c - 0.0).abs() < 1e-9 || (*c - 10.0).abs() < 1e-9));
    }
}

/// The cylinder's classes: the seam answers "seam" with no dihedral (the
/// C++ skips the computation there), the two cap circles answer convex at
/// 90 degrees, and the arc lengths are the analytic ones (2*pi*r rim,
/// h seam).
#[test]
fn cylinder_dihedral_block_seam_and_caps() {
    let c = Body::cylinder(
        glam::DVec3::ZERO,
        glam::DVec3::Z,
        glam::DVec3::X,
        5.0,
        10.0,
    )
    .unwrap();
    let doc: serde_json::Value =
        serde_json::from_str(&c.dump_topology_json()).unwrap();
    let mut classes: Vec<&str> = Vec::new();
    for e in doc["edges"].as_array().unwrap() {
        let class = e["class"].as_str().unwrap();
        classes.push(class);
        let len = e["length"].as_f64().expect("length");
        match class {
            "seam" => {
                assert!(e["dihedral_deg"].is_null(), "seam carries no dihedral");
                assert!((len - 10.0).abs() < 1e-9, "seam length {len}");
            }
            "convex" => {
                let deg = e["dihedral_deg"].as_f64().unwrap();
                assert!((deg - 90.0).abs() < 1e-6, "cap dihedral {deg}");
                let want = 2.0 * std::f64::consts::PI * 5.0;
                assert!((len - want).abs() < 1e-6, "rim length {len} vs {want}");
            }
            other => panic!("unexpected class {other}"),
        }
    }
    classes.sort();
    classes.dedup();
    assert_eq!(classes, vec!["convex", "seam"]);
}

// ---------------------------------------------------------------------------
// The cross-kernel audit: the SolidCore arm's dump against the OCCT arm's,
// same geometry, same schema — the audit format of record comparing two
// backends in one process.
// ---------------------------------------------------------------------------

/// The multiset key of one edge: (curve class, dihedral class placeholder,
/// range span) — the id spaces of the two walks differ, the answers may
/// not.
#[test]
fn solidcore_box_dump_agrees_with_the_occt_dump() {
    use std::collections::BTreeMap;

    let occt = Body::box_solid(10.0, 10.0, 10.0).unwrap();
    let sc = Body::solidcore_box(10.0, 10.0, 10.0).unwrap();
    let a: serde_json::Value = serde_json::from_str(&occt.dump_topology_json()).unwrap();
    let b: serde_json::Value = serde_json::from_str(&sc.dump_topology_json()).unwrap();

    // The summary: identical counts, identical surface distribution.
    for key in ["faces", "edges", "vertices"] {
        assert_eq!(a["summary"][key], b["summary"][key], "summary.{key}");
    }
    assert_eq!(
        a["summary"]["surface_types"], b["summary"]["surface_types"],
        "surface types {:?} vs {:?}",
        a["summary"]["surface_types"], b["summary"]["surface_types"]
    );
    assert_eq!(a["summary"]["surface_types"]["PLANE"], 6);

    // The per-face edge multiplicity multiset (the wire forms agree).
    let mul = |v: &serde_json::Value| -> Vec<usize> {
        let mut v: Vec<usize> = v["faces"]
            .as_array()
            .unwrap()
            .iter()
            .map(|f| f["edges"].as_array().unwrap().len())
            .collect();
        v.sort();
        v
    };
    assert_eq!(mul(&a), mul(&b), "face edge multiplicities");

    // The edge curve-class histogram: 12 lines on both kernels.
    let curves = |v: &serde_json::Value| -> BTreeMap<String, usize> {
        let mut m = BTreeMap::new();
        for e in v["edges"].as_array().unwrap() {
            *m.entry(e["curve"].as_str().unwrap().to_string()).or_insert(0) += 1;
        }
        m
    };
    assert_eq!(curves(&a), curves(&b), "edge curve classes");

    // The corner-point sets: the same eight grid corners.
    let pts = |v: &serde_json::Value| -> Vec<Vec<i64>> {
        let mut pts: Vec<Vec<i64>> = v["vertices"]
            .as_array()
            .unwrap()
            .iter()
            .map(|p| {
                let mut q: Vec<i64> = p["point"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|c| (c.as_f64().unwrap() * 1e6).round() as i64)
                    .collect();
                q.sort();
                q
            })
            .collect();
        pts.sort();
        pts
    };
    assert_eq!(pts(&a), pts(&b), "the corner sets");
}

/// The SolidCore cylinder: the seam multiplicity (the lateral face lists
/// its seam edge twice), the 2*pi rims — and TWO PINNED FINDINGS from the
/// first SolidCore walk: (1) the lateral surface answers CONICAL_SURFACE
/// (SMLib models cylinders as equal-radius cones and 1.0.1 exposes no
/// public is-cylindrical accessor — an upstream card; the OCCT-audit
/// vocabulary would name it CYLINDRICAL_SURFACE, and the cross-kernel
/// surface diff surfaces exactly this), (2) the solid reads as TWO closed
/// shells where the OCCT form carries one — the probe-verified SMLib
/// structure: every boundary is modeled twice, the material region's shell
/// and the void/infinite region's mirror shell over the same faces. The
/// faceuse->face grouping (the tranche-3 walk) resolves the material side:
/// every face points at the material shell (shell_id 1), the material
/// shell carries the solid, the mirror shell lists the same faces
/// unparented.
#[test]
fn solidcore_cylinder_dump_keeps_the_seam_multiplicity() {
    let sc = Body::solidcore_cylinder(glam::DVec3::ZERO, 5.0, 10.0).unwrap();
    let d: serde_json::Value = serde_json::from_str(&sc.dump_topology_json()).unwrap();
    assert_eq!(d["summary"]["faces"], 3);
    assert_eq!(d["summary"]["edges"], 3);
    assert_eq!(d["summary"]["vertices"], 2);
    assert_eq!(d["summary"]["surface_types"]["CONICAL_SURFACE"], 1);
    assert_eq!(d["summary"]["closed_shells"], 2, "the pinned shell structure");
    // The lateral face: 4 wire occurrences (two rims + the seam twice).
    let lateral = d["faces"]
        .as_array()
        .unwrap()
        .iter()
        .find(|f| f["surface_type"] == "CONICAL_SURFACE")
        .expect("the lateral face");
    let mut counts: std::collections::BTreeMap<u64, usize> = Default::default();
    for e in lateral["edges"].as_array().unwrap() {
        *counts.entry(e.as_u64().unwrap()).or_insert(0) += 1;
    }
    assert!(
        counts.values().any(|&n| n == 2),
        "the seam edge carries wire multiplicity 2: {counts:?}"
    );

    // The faceuse->face grouping: every face joins the MATERIAL shell
    // (the shell a face bounds through its solid); the void/infinite-side
    // mirror lists the same faces but stays unparented, and the solid
    // owns exactly the material shell.
    let shells = d["shells"].as_array().unwrap();
    let material = shells
        .iter()
        .find(|s| s["solid_id"] == 0)
        .expect("the material shell");
    let mirror = shells
        .iter()
        .find(|s| s["solid_id"] == -1)
        .expect("the mirror shell");
    assert_eq!(material["faces"].as_array().unwrap().len(), 3);
    assert_eq!(mirror["faces"].as_array().unwrap().len(), 3);
    let material_idx = material["id"].as_u64().unwrap();
    for f in d["faces"].as_array().unwrap() {
        assert_eq!(f["shell_id"], material_idx as i64, "the face's shell");
    }
    assert_eq!(d["solids"][0]["shells"], serde_json::json!([material_idx]));
}

/// The multi-body SolidCore forms the single-shell shortcut could not
/// answer: the disjoint two-box fuse is TWO solids (each region its own
/// solid over its own material shell, the mirror shells unparented), and
/// the concentric cavity cut is ONE solid over TWO material shells (the
/// outer boundary + the cavity walls — the OCCT solid-with-hole form),
/// flanked by the void-side mirrors.
#[test]
fn solidcore_multi_solid_and_cavity_grouping() {
    let a = Body::solidcore_box_at(glam::DVec3::ZERO, 10.0, 10.0, 10.0).unwrap();
    let b = Body::solidcore_box_at(glam::DVec3::new(20.0, 0.0, 0.0), 10.0, 10.0, 10.0).unwrap();
    let fused = a.boolean(&b, BoolOp::Union).expect("the disjoint fuse");
    let d: serde_json::Value = serde_json::from_str(&fused.dump_topology_json()).unwrap();
    assert_eq!(d["summary"]["faces"], 12);
    assert_eq!(d["summary"]["manifold_solids"], 2);
    // Four shells (two boundaries x material/void mirror); each solid owns
    // exactly one of them; every face claims its material shell.
    let shells = d["shells"].as_array().unwrap();
    assert_eq!(shells.len(), 4, "two boundaries, material + mirror each");
    let solids = d["solids"].as_array().unwrap();
    assert_eq!(solids.len(), 2);
    for s in solids {
        let own: Vec<u64> = s["shells"]
            .as_array()
            .unwrap()
            .iter()
            .map(|x| x.as_u64().unwrap())
            .collect();
        assert_eq!(own.len(), 1, "one boundary shell per solid: {own:?}");
        let shell_faces = shells[own[0] as usize]["faces"].as_array().unwrap().len();
        assert_eq!(shell_faces, 6, "the solid's material shell carries 6 faces");
    }
    let material_ids: std::collections::HashSet<u64> = solids
        .iter()
        .flat_map(|s| s["shells"].as_array().unwrap().iter().map(|x| x.as_u64().unwrap()))
        .collect();
    for f in d["faces"].as_array().unwrap() {
        let shell = f["shell_id"].as_u64().expect("the face's material shell");
        assert!(material_ids.contains(&shell), "shell {shell} is a material shell");
    }

    // The cavity: cube minus the centered inner cube. THE CONTAINED-CUT
    // CARD RESOLVED (2026-12-12): the degradation's root cause was the
    // clone's cleared geometry-owner fields — the DS's cache-tree owner
    // filter drops every curve/surface of an unrestamped clone, so the
    // merge sees no contact on the strictly-contained family. The operand
    // restamp (`clone_operand`: the original's owner values copied back
    // byte-for-byte, surfaces AND curves, before consumption) fixes the
    // family: the triple answers the true volumes exactly (the probe:
    // cut 936 / fuse 1000 / intersection 64 on the 4^3 tool; here cut =
    // 1000 - 216). The guard stays as the honest defense-in-depth.
    let outer = Body::solidcore_box_at(glam::DVec3::ZERO, 10.0, 10.0, 10.0).unwrap();
    let inner = Body::solidcore_box_at(glam::DVec3::new(2.0, 2.0, 2.0), 6.0, 6.0, 6.0).unwrap();
    let nested_triple = [
        (BoolOp::Cut, 784.0, "the cavity"),
        (BoolOp::Union, 1000.0, "the tool nests inside the target"),
        (BoolOp::Intersection, 216.0, "the inner cube"),
    ];
    for (op, want, why) in nested_triple {
        let r = outer
            .boolean(&inner, op)
            .unwrap_or_else(|e| panic!("{op:?}: the nested family serves since the restamp: {e}"));
        close(&format!("nested {op:?} volume ({why})"), r.volume(), want, 1e-9);
    }
    // The operands unchanged (contract §4).
    close("outer unchanged", outer.volume(), 1000.0, 1e-9);
    close("inner unchanged", inner.volume(), 216.0, 1e-9);
    // The cavity result's dump: THE VOID-REGION FORM (the dump door's
    // missing case — the cavity region is a void region that is NOT the
    // infinite one; the material region carries both boundaries, so one
    // solid owns two shells and every face claims one of them).
    let cavity = outer.boolean(&inner, BoolOp::Cut).expect("the cavity cut");
    close("cavity volume", cavity.volume(), 784.0, 1e-9);
    let d: serde_json::Value = serde_json::from_str(&cavity.dump_topology_json()).unwrap();
    assert_eq!(d["summary"]["faces"], 12, "six outer + six cavity faces");
    assert_eq!(d["summary"]["manifold_solids"], 1, "one material region");
    let shells = d["shells"].as_array().unwrap();
    assert_eq!(shells.len(), 4, "two boundaries x material/mirror");
    let solids = d["solids"].as_array().unwrap();
    assert_eq!(solids.len(), 1);
    let owned: Vec<u64> = solids[0]["shells"]
        .as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_u64().unwrap())
        .collect();
    assert_eq!(owned.len(), 2, "the material region owns both boundaries");
    let material_ids: std::collections::HashSet<u64> = owned.into_iter().collect();
    for f in d["faces"].as_array().unwrap() {
        let shell = f["shell_id"].as_u64().expect("the face's material shell");
        assert!(
            material_ids.contains(&shell),
            "shell {shell} is a material-region shell"
        );
    }
    // The disjoint pair serves on all three ops (the same volumes are the
    // legitimate answers there).
    let far = Body::solidcore_box_at(glam::DVec3::new(50.0, 0.0, 0.0), 5.0, 5.0, 5.0).unwrap();
    close(
        "disjoint union",
        outer.boolean(&far, BoolOp::Union).expect("the disjoint union").volume(),
        1125.0,
        1e-9,
    );
    close(
        "disjoint intersection",
        outer
            .boolean(&far, BoolOp::Intersection)
            .expect("the disjoint intersection")
            .volume(),
        0.0,
        1e-9,
    );
    close(
        "disjoint cut keeps the target",
        outer.boolean(&far, BoolOp::Cut).expect("the disjoint cut").volume(),
        1000.0,
        1e-9,
    );
}

/// The through-hole face loops (the intersection-tool cut serves exactly
/// where the contained one degrades — see the pinned form above): the box
/// minus a vertical cylinder answers the exact volume, two capped faces
/// carrying FIVE wire occurrences each (the four square edges + the hole
/// circle riding the same face record), the hole wall in the CONICAL
/// vocabulary (the pinned equal-radius-cone finding), and the tessellate
/// door serves the holed caps through the ring refinement.
#[test]
fn solidcore_through_hole_face_loops() {
    let outer = Body::solidcore_box_at(glam::DVec3::ZERO, 10.0, 10.0, 10.0).unwrap();
    let tool = Body::solidcore_cylinder(glam::DVec3::new(5.0, 5.0, -1.0), 2.0, 12.0).unwrap();
    let cut = outer.boolean(&tool, BoolOp::Cut).expect("the through-hole cut");
    let d: serde_json::Value = serde_json::from_str(&cut.dump_topology_json()).unwrap();
    close(
        "through-hole volume",
        cut.volume(),
        1000.0 - std::f64::consts::PI * 4.0 * 10.0,
        1e-6,
    );
    assert_eq!(d["summary"]["faces"], 7);
    assert_eq!(d["summary"]["edges"], 15);
    assert_eq!(d["summary"]["vertices"], 10);
    assert_eq!(d["summary"]["surface_types"]["PLANE"], 6);
    assert_eq!(d["summary"]["surface_types"]["CONICAL_SURFACE"], 1);
    // The capped faces carry the hole loop: 4 square wire occurrences +
    // the circle (its seam occurrences ride the wall face).
    let fives = d["faces"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|f| f["edges"].as_array().unwrap().len() == 5)
        .count();
    assert_eq!(fives, 2, "the two capped faces carry the hole loop");
    // The hole wall: two rims + the seam twice.
    let wall = d["faces"]
        .as_array()
        .unwrap()
        .iter()
        .find(|f| f["surface_type"] == "CONICAL_SURFACE")
        .expect("the hole wall");
    assert_eq!(wall["edges"].as_array().unwrap().len(), 4, "2 rims + seam x2");
    // The display mesh serves the holed caps (the ring refinement emits
    // the annulus around the circle).
    let t = cut.tessellate(&rcad_core::TessellationOptions::default());
    assert!(!t.indices.is_empty() && t.indices.len() % 3 == 0);
    assert!(!t.line_indices.is_empty(), "the boundary edges ride the mesh");
    assert_eq!(t.face_ranges.len(), 7);
}

/// A tiny `close` for the numeric anchor of this file's SolidCore pins.
fn close(tag: &str, got: f64, want: f64, tol: f64) {
    assert!(
        (got - want).abs() <= tol,
        "{tag}: {got} != {want} (tol {tol})"
    );
}
