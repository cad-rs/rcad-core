//! The neutral topology JSON dump — the cross-backend audit format of
//! record (the `backend.rs` exchange clause). The record structs and the
//! JSON emitter are shared by the SolidCore dump and the Thrivima dump.

pub(crate) struct FaceRec {
    pub(crate) surface_type: &'static str,
    pub(crate) shell_id: isize,
    pub(crate) edge_ids: Vec<usize>,
    pub(crate) vert_ids: Vec<usize>,
}

pub(crate) struct EdgeRec {
    pub(crate) v_start: isize,
    pub(crate) v_end: isize,
    pub(crate) curve: &'static str,
    pub(crate) range: [f64; 2],
    pub(crate) vparams: [Option<f64>; 2],
    pub(crate) periodic: bool,
    pub(crate) period: f64,
    pub(crate) midpoint: Option<[f64; 3]>,
    pub(crate) length: Option<f64>,
    pub(crate) dihedral_deg: Option<f64>,
    pub(crate) class: &'static str,
    pub(crate) face_ids: Vec<usize>,
}

pub(crate) struct VertRec {
    pub(crate) point: [f64; 3],
    pub(crate) face_ids: Vec<usize>,
    pub(crate) edge_ids: Vec<usize>,
}

pub(crate) struct ShellRec {
    pub(crate) closed: bool,
    pub(crate) solid_id: isize,
    pub(crate) face_ids: Vec<usize>,
}

pub(crate) fn emit_json(
    file_label: &str,
    faces: &[FaceRec],
    edges: &[EdgeRec],
    verts: &[VertRec],
    shells: &[ShellRec],
    solids: &[Vec<usize>],
) -> String {
    let mut surface_types = std::collections::BTreeMap::new();
    for f in faces {
        *surface_types.entry(f.surface_type).or_insert(0usize) += 1;
    }
    let closed = shells.iter().filter(|s| s.closed).count();
    let open = shells.len() - closed;

    let doc = serde_json::json!({
        "file": file_label,
        "summary": {
            "manifold_solids": solids.len(),
            "closed_shells": closed,
            "open_shells": open,
            "faces": faces.len(),
            "edges": edges.len(),
            "vertices": verts.len(),
            "surface_types": surface_types,
        },
        "solids": solids
            .iter()
            .enumerate()
            .map(|(id, shells)| serde_json::json!({ "id": id, "shells": shells }))
            .collect::<Vec<_>>(),
        "shells": shells
            .iter()
            .enumerate()
            .map(|(id, s)| serde_json::json!({
                "id": id,
                "type": if s.closed { "CLOSED_SHELL" } else { "OPEN_SHELL" },
                "solid_id": s.solid_id,
                "faces": s.face_ids,
            }))
            .collect::<Vec<_>>(),
        "faces": faces
            .iter()
            .enumerate()
            .map(|(id, f)| serde_json::json!({
                "id": id,
                "surface_type": f.surface_type,
                "shell_id": f.shell_id,
                "edges": f.edge_ids,
                "vertices": f.vert_ids,
            }))
            .collect::<Vec<_>>(),
        "edges": edges
            .iter()
            .enumerate()
            .map(|(id, e)| serde_json::json!({
                "id": id,
                "v_start": e.v_start,
                "v_end": e.v_end,
                "curve": e.curve,
                "range": e.range,
                "vparams": e.vparams,
                "periodic": e.periodic,
                "period": e.period,
                "faces": e.face_ids,
                "midpoint": e.midpoint,
                "length": e.length,
                "dihedral_deg": e.dihedral_deg,
                "class": e.class,
            }))
            .collect::<Vec<_>>(),
        "vertices": verts
            .iter()
            .enumerate()
            .map(|(id, v)| serde_json::json!({
                "id": id,
                "point": v.point,
                "faces": v.face_ids,
                "edges": v.edge_ids,
            }))
            .collect::<Vec<_>>(),
    });
    serde_json::to_string(&doc).expect("the topology dump serializes")
}

/// The honest empty graph of a topology-less backend: the same contract
/// the topology count doors honor (zeros, never wrong values).
pub fn empty_graph() -> String {
    serde_json::json!({
        "file": "",
        "summary": {
            "manifold_solids": 0,
            "closed_shells": 0,
            "open_shells": 0,
            "faces": 0,
            "edges": 0,
            "vertices": 0,
            "surface_types": {},
        },
        "solids": [],
        "shells": [],
        "faces": [],
        "edges": [],
        "vertices": [],
    })
    .to_string()
}
