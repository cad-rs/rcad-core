//! The Thrivima-implemented OCCT payload: the shape roots the new
//! OcctBackend reads. The payload is `Vec<occt_topo::Shape>` — Thrivima's
//! own model (Arc TShapes + real Locations, no pool table).
//!
//! The producers (the Body primitive/boolean constructors) mint these;
//! the doors read them through the [`crate::thrivima_bridge`].

use glam::DVec3;
use occt_topo::Shape;

/// The Thrivima payload of one body: the caller-held root shapes.
#[derive(Debug, Clone, Default)]
pub struct OcctRustPayload {
    /// The root shape occurrences.
    pub roots: Vec<Shape>,
}

impl OcctRustPayload {
    /// An empty payload.
    pub fn new() -> Self {
        Self::default()
    }

    /// Publish the roots as a body (the producer door).
    pub fn into_body(self) -> crate::Body {
        crate::Body {
            repr: std::sync::Arc::new(std::sync::Mutex::new(
                crate::repr::ShapeRepr::OcctRust(self),
            )),
        }
    }
}

/// Publish Thrivima roots as a body (the free-form producer door).
pub fn body_from_thrivima(roots: Vec<Shape>) -> crate::Body {
    crate::occt_payload::OcctRustPayload { roots }.into_body()
}

/// The Thrivima boolean: `occt-bop`'s Fuse/Cut/Common over two Thrivima
/// bodies' root shapes. The results mint as OcctRust payloads (the
/// producers' own engine).
pub fn thrivima_boolean(
    a: &OcctRustPayload,
    b: &OcctRustPayload,
    op: crate::BoolOp,
) -> crate::Result<OcctRustPayload> {
    use occt_bop::brepalgoapi::boolean_op::BooleanOperation;
    use occt_bop::bopalgo::Operation;
    let shape1 = compound_or_single(&a.roots);
    let shape2 = compound_or_single(&b.roots);
    let operation = match op {
        crate::BoolOp::Union => Operation::Fuse,
        crate::BoolOp::Intersection => Operation::Common,
        crate::BoolOp::Cut => Operation::Cut,
    };
    let mut boolean = BooleanOperation::with_shapes(shape1, shape2, operation);
    boolean.build();
    if !boolean.is_done() {
        return Err(crate::GeometryError::Failed(format!(
            "thrivima boolean {op:?}: the engine did not converge"
        )));
    }
    let result = boolean.shape().clone();
    Ok(OcctRustPayload { roots: vec![result] })
}

/// The single root shape of a roots list (a lone root answers itself; a
/// multi-root set compounds — the boolean engines take one argument
/// shape).
fn compound_or_single(roots: &[Shape]) -> Shape {
    if roots.len() == 1 {
        return roots[0].clone();
    }
    let builder = occt_topo::Builder;
    let compound = builder.make_compound();
    for r in roots {
        let _ = builder.add(compound.as_shape(), r);
    }
    compound.into_shape()
}


// ---------------------------------------------------------------------------
// The container v2: the Thrivima serialization (.brep text per root, a
// magic prefix for the format gate).
// ---------------------------------------------------------------------------

/// The container v2 magic (the format gate: v1 (rocct pool JSON) starts
/// with `{`; the SMLib form starts with `Version `; v2 starts with this).
pub const CONTAINER_V2_MAGIC: &str = "OCCR2:";

/// Encode the Thrivima payload's roots as container v2 text (one .brep
/// text block per root, separated by the magic line).
pub fn to_container_string(payload: &OcctRustPayload) -> String {
    let mut out = String::with_capacity(1024 * payload.roots.len());
    out.push_str(CONTAINER_V2_MAGIC);
    out.push('\n');
    for root in &payload.roots {
        out.push_str(&occt_shapediff::brep_write::write(root));
        out.push('\n');
        out.push_str(CONTAINER_V2_MAGIC);
        out.push('\n');
    }
    out
}

/// Decode container v2 text back into a Thrivima payload (the .brep text
/// blocks between the magic lines).
pub fn from_container_string(text: &str) -> crate::Result<OcctRustPayload> {
    let mut roots = Vec::new();
    let mut current: Option<String> = None;
    for line in text.lines() {
        if line == CONTAINER_V2_MAGIC {
            if let Some(block) = current.take() {
                let read = occt_topo::brep_tools::read(&block).map_err(|e| {
                    crate::GeometryError::Failed(format!("container v2 read: {e}"))
                })?;
                roots.push(read.shape);
            }
        } else if let Some(block) = &mut current {
            block.push_str(line);
            block.push('\n');
        } else {
            current = Some(format!("{line}\n"));
        }
    }
    if let Some(block) = current.take() {
        let read = occt_topo::brep_tools::read(&block).map_err(|e| {
            crate::GeometryError::Failed(format!("container v2 read: {e}"))
        })?;
        roots.push(read.shape);
    }
    if roots.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "container v2: no .brep blocks decoded".into(),
        ));
    }
    Ok(OcctRustPayload { roots })
}

/// The Thrivima fillet: `occt-fillet`'s MakeFillet over the body's shape,
/// selecting edges by their vertex-endpoint signature (the same matching
/// the OCCT-form fillet door carries).
pub fn thrivima_fillet(
    payload: &OcctRustPayload,
    radius: f64,
    edge_sigs: &[([f64; 3], [f64; 3])],
) -> crate::Result<OcctRustPayload> {
    use occt_fillet::brep_fillet_api::MakeFillet;
    let shape = compound_or_single(&payload.roots);
    let mut mkf = MakeFillet::new(shape.clone());
    let mut matched = 0usize;
    for root in &payload.roots {
        for (e, _) in edge_shapes_with_vertices(root) {
            let (p_start, p_end) = e;
            for sig in edge_sigs {
                if points_match(&p_start, &sig.0) && points_match(&p_end, &sig.1)
                    || points_match(&p_start, &sig.1) && points_match(&p_end, &sig.0)
                {
                    if let Some(edge) = find_edge_by_vertices(root, &p_start, &p_end) {
                        mkf.add_radius(radius, &edge);
                        matched += 1;
                    }
                    break;
                }
            }
        }
    }
    if matched == 0 {
        return Err(crate::GeometryError::Failed(
            "thrivima fillet: no edge matched the signatures".into(),
        ));
    }
    mkf.build();
    if !mkf.is_done() {
        return Err(crate::GeometryError::Failed(
            "thrivima fillet: the engine did not converge".into(),
        ));
    }
    let result = mkf.shape().map_err(|e| {
        crate::GeometryError::Failed(format!("thrivima fillet shape: {e}"))
    })?;
    Ok(OcctRustPayload { roots: vec![result.clone()] })
}

/// The Thrivima chamfer (symmetric distance form).
pub fn thrivima_chamfer(
    payload: &OcctRustPayload,
    distance: f64,
    edge_sigs: &[([f64; 3], [f64; 3])],
) -> crate::Result<OcctRustPayload> {
    use occt_fillet::brep_fillet_api::MakeChamfer;
    let shape = compound_or_single(&payload.roots);
    let mut mkc = MakeChamfer::new(shape.clone());
    let mut matched = 0usize;
    for root in &payload.roots {
        for (p_start, p_end) in edge_endpoint_pairs(root) {
            for sig in edge_sigs {
                if points_match(&p_start, &sig.0) && points_match(&p_end, &sig.1)
                    || points_match(&p_start, &sig.1) && points_match(&p_end, &sig.0)
                {
                    if let Some(edge) = find_edge_by_vertices(root, &p_start, &p_end) {
                        mkc.add_sym(distance, &edge);
                        matched += 1;
                    }
                    break;
                }
            }
        }
    }
    if matched == 0 {
        return Err(crate::GeometryError::Failed(
            "thrivima chamfer: no edge matched the signatures".into(),
        ));
    }
    mkc.build();
    if !mkc.is_done() {
        return Err(crate::GeometryError::Failed(
            "thrivima chamfer: the engine did not converge".into(),
        ));
    }
    let result = mkc.shape().map_err(|e| {
        crate::GeometryError::Failed(format!("thrivima chamfer shape: {e}"))
    })?;
    Ok(OcctRustPayload { roots: vec![result.clone()] })
}

fn points_match(a: &[f64; 3], b: &[f64; 3]) -> bool {
    (a[0] - b[0]).abs() < 1e-7
        && (a[1] - b[1]).abs() < 1e-7
        && (a[2] - b[2]).abs() < 1e-7
}

/// The edge occurrences' world endpoint pairs under a root (the
/// signature-matching source).
fn edge_endpoint_pairs(
    root: &Shape,
) -> Vec<([f64; 3], [f64; 3])> {
    use occt_topo::ShapeEnum;
    let mut out = Vec::new();
    let mut seen: std::collections::HashSet<usize> = Default::default();
    fn walk(
        s: &Shape,
        seen: &mut std::collections::HashSet<usize>,
        out: &mut Vec<([f64; 3], [f64; 3])>,
    ) {
        if s.shape_type() == ShapeEnum::Edge {
            if seen.insert(s.tshape_addr()) {
                if let Some((a, b)) = edge_vertices(s) {
                    out.push((a, b));
                }
            }
            return;
        }
        for c in crate::thrivima_bridge::shape_children(s) {
            walk(&c, seen, out);
        }
    }
    walk(root, &mut seen, &mut out);
    out
}

/// The vertex world points of one edge (its vertex children).
fn edge_vertices(s: &Shape) -> Option<([f64; 3], [f64; 3])> {
    let mut pts = Vec::new();
    for v in crate::thrivima_bridge::shape_children(s) {
        if v.shape_type() == occt_topo::ShapeEnum::Vertex {
            if let Some(p) = crate::thrivima_bridge::vertex_world_point(&v) {
                pts.push(p);
            }
        }
    }
    if pts.len() == 2 {
        let a = [pts[0].x, pts[0].y, pts[0].z];
        let b = [pts[1].x, pts[1].y, pts[1].z];
        Some((a, b))
    } else {
        None
    }
}

/// The edge endpoint pairs with the world placement (a simpler form the
/// fillet matcher uses).
fn edge_shapes_with_vertices(root: &Shape) -> Vec<(([f64; 3], [f64; 3]), ())> {
    let mut out = Vec::new();
    for (a, b) in edge_endpoint_pairs(root) {
        out.push(((a, b), ()));
    }
    out
}

/// Find the edge shape whose vertex endpoints match the pair.
fn find_edge_by_vertices(root: &Shape, p_start: &[f64; 3], p_end: &[f64; 3]) -> Option<occt_topo::Edge> {
    use occt_topo::ShapeEnum;
    let mut stack = vec![root.clone()];
    let mut seen: std::collections::HashSet<usize> = Default::default();
    while let Some(s) = stack.pop() {
        if !seen.insert(s.tshape_addr()) {
            continue;
        }
        if s.shape_type() == ShapeEnum::Edge {
            if let Some((a, b)) = edge_vertices(&s) {
                if (points_match(&a, p_start) && points_match(&b, p_end))
                    || (points_match(&a, p_end) && points_match(&b, p_start))
                {
                    if let Ok(edge) = occt_topo::Edge::try_from(s.clone()) {
                        return Some(edge);
                    }
                }
            }
        }
        for c in crate::thrivima_bridge::shape_children(&s) {
            stack.push(c);
        }
    }
    None
}

/// The audit dump over the Thrivima payload: the SAME JSON schema the
/// kernel-form walk emits (summary counts, surface_types in STEP class
/// words, the edges list with their Geom class words) — the
/// `TopologySignature` and the cross-backend diff read this door.
pub fn thrivima_topology_dump(payload: &OcctRustPayload) -> String {
    use crate::geom_value::{CurveValue, SurfaceValue};
    use crate::topology::TopoKind;
    let roots = &payload.roots;
    let kinds: Vec<TopoKind> = roots
        .iter()
        .flat_map(crate::thrivima_bridge::walk_shape_kinds)
        .collect();
    let mut edges = 0usize;
    let mut vertices = 0usize;
    let mut shells = 0usize;
    let solids = crate::thrivima_bridge::thrivima_count_kind(roots, TopoKind::Solid);
    // Faces are counted by OCCURRENCE: a prism's top cap shares the bottom
    // cap's TShape as a reversed located instance, so a box reads 6 faces
    // over 5 face TShapes. `walk_shape_kinds` dedups by TShape and is the
    // right count for edges/vertices/shells, not for faces.
    let n_faces = crate::thrivima_bridge::thrivima_count_kind(roots, TopoKind::Face);
    for k in &kinds {
        match k {
            TopoKind::Face => {}
            TopoKind::Edge => edges += 1,
            TopoKind::Vertex => vertices += 1,
            TopoKind::Shell => shells += 1,
            _ => {}
        }
    }
    let mut surface_types: std::collections::BTreeMap<String, u64> = Default::default();
    for i in 0..n_faces {
        let Some(f) = crate::thrivima_bridge::thrivima_nth_face(roots, i) else {
            continue;
        };
        let word = match crate::thrivima_bridge::face_surface_value(&f) {
            Some(SurfaceValue::Plane { .. }) => "PLANE",
            Some(SurfaceValue::Cylinder { .. }) => "CYLINDRICAL_SURFACE",
            Some(SurfaceValue::Cone { .. }) => "CONICAL_SURFACE",
            Some(SurfaceValue::Sphere { .. }) => "SPHERICAL_SURFACE",
            Some(SurfaceValue::Torus { .. }) => "TOROIDAL_SURFACE",
            Some(_) => "B_SPLINE_SURFACE_WITH_KNOTS",
            None => "UNKNOWN_SURFACE",
        };
        *surface_types.entry(word.to_string()).or_insert(0) += 1;
    }
    let mut edge_rows: Vec<serde_json::Value> = Vec::with_capacity(edges);
    for i in 0..edges {
        let word = crate::thrivima_bridge::thrivima_nth_edge(roots, i)
            .and_then(|e| crate::thrivima_bridge::edge_curve_local(&e))
            .map(|(curve, _)| match curve {
                CurveValue::Line { .. } => "Geom_Line",
                CurveValue::Circle { .. } => "Geom_Circle",
                CurveValue::Ellipse { .. } => "Geom_Ellipse",
                CurveValue::Hyperbola { .. } => "Geom_Hyperbola",
                CurveValue::Parabola { .. } => "Geom_Parabola",
                _ => "Geom_BSplineCurve",
            })
            .unwrap_or("NONE");
        edge_rows.push(serde_json::json!({ "curve": word }));
    }
    // Face rows: one per occurrence, with the surface type and the edge /
    // vertex counts under that face (the report surface's topology view).
    fn count_under(
        shape: &occt_topo::Shape,
        kind: TopoKind,
    ) -> usize {
        let mut count = usize::from(crate::thrivima_bridge::shape_kind(shape) == kind);
        for child in crate::thrivima_bridge::shape_children(shape) {
            count += count_under(&child, kind);
        }
        count
    }
    let mut face_rows: Vec<serde_json::Value> = Vec::with_capacity(n_faces);
    for i in 0..n_faces {
        let Some(f) = crate::thrivima_bridge::thrivima_nth_face(roots, i) else {
            continue;
        };
        let word = match crate::thrivima_bridge::face_surface_value(&f) {
            Some(SurfaceValue::Plane { .. }) => "PLANE",
            Some(SurfaceValue::Cylinder { .. }) => "CYLINDRICAL_SURFACE",
            Some(SurfaceValue::Cone { .. }) => "CONICAL_SURFACE",
            Some(SurfaceValue::Sphere { .. }) => "SPHERICAL_SURFACE",
            Some(SurfaceValue::Torus { .. }) => "TOROIDAL_SURFACE",
            Some(_) => "B_SPLINE_SURFACE_WITH_KNOTS",
            None => "UNKNOWN_SURFACE",
        };
        face_rows.push(serde_json::json!({
            "id": i,
            "surface_type": word,
            "edges": count_under(&f, TopoKind::Edge),
            "vertices": count_under(&f, TopoKind::Vertex),
        }));
    }
    serde_json::json!({
        "file": "",
        "summary": {
            "manifold_solids": solids,
            "closed_shells": shells,
            "open_shells": 0,
            "faces": n_faces,
            "edges": edges,
            "vertices": vertices,
            "surface_types": surface_types,
        },
        "solids": (0..solids).map(|i| serde_json::json!({ "index": i })).collect::<Vec<_>>(),
        "shells": [],
        "faces": face_rows,
        "edges": edge_rows,
        "vertices": [],
    })
    .to_string()
}

/// STEP import: `occt-io`'s read over the Thrivima payload (the
/// imported shape mints as an OcctRust body).
pub fn import_step(text: &str) -> crate::Result<crate::Body> {
    let import = occt_io::read_step(text.as_bytes())
        .map_err(|e| crate::GeometryError::Failed(format!("step import: {e}")))?;
    Ok(crate::occt_payload::body_from_thrivima(vec![import.shape]))
}

/// STEP export: `occt-io`'s write over the Thrivima payload (the
/// compound of the roots; AP214 mm).
pub fn export_step(payload: &OcctRustPayload, product_name: &str) -> crate::Result<String> {
    let shape = compound_or_single(&payload.roots);
    occt_io::write_step(&shape, product_name)
        .map_err(|e| crate::GeometryError::Failed(format!("step export: {e}")))
}

/// The Thrivima validity check: `occt-check`'s Analyzer over the payload's
/// shape (the `is_valid` door's Thrivima arm).
pub fn thrivima_is_valid(payload: &OcctRustPayload) -> Option<bool> {
    let shape = compound_or_single(&payload.roots);
    let analyzer = occt_check::Analyzer::new(&shape, true).ok()?;
    analyzer.is_valid_shape().ok()
}

/// The Thrivima tessellation: `occt-mesh`'s IncrementalMesh over the
/// payload's shape — the triangulation nodes/triangles extracted from the
/// MeshResult (the display pipeline's Thrivima form).
pub fn thrivima_tessellate(
    payload: &OcctRustPayload,
    linear_deflection: f64,
    angular_deflection: f64,
) -> crate::Result<(Vec<[f64; 3]>, Vec<u32>)> {
    use occt_mesh::IncrementalMesh;
    let shape = compound_or_single(&payload.roots);
    let mesh = IncrementalMesh::new(&shape, linear_deflection, false, angular_deflection);
    let result = mesh.result();
    let mut nodes: Vec<[f64; 3]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    // The MeshResult carries `faces: Vec<(Face, Option<Triangulation>)>` —
    // each face's Triangulation has its own 1-based node list and triangle
    // indices; the display vertices are offset-copied into one flat array.
    for (_, tri_opt) in &result.faces {
        let Some(tri) = tri_opt else { continue };
        let base = nodes.len() as u32;
        for node in &tri.nodes {
            nodes.push([node.x(), node.y(), node.z()]);
        }
        // The MeshResult's triangles carry 1-BASED node indices (the
        // Poly_Triangulation convention) — fold to 0-based.
        for t in &tri.triangles {
            indices.push(base + t[0] as u32 - 1);
            indices.push(base + t[1] as u32 - 1);
            indices.push(base + t[2] as u32 - 1);
        }
    }
    Ok((nodes, indices))
}

/// The Thrivima bounding box: `occt-bnd`'s BRepBndLib::Add over the
/// payload's shape (the `bounding_box` door's Thrivima arm).
pub fn thrivima_bounding_box(payload: &OcctRustPayload) -> Option<[glam::DVec3; 2]> {
    use occt_bnd::brep_bnd_lib;
    let shape = compound_or_single(&payload.roots);
    let mut box3d = occt_bnd::BndBox::default();
    brep_bnd_lib::add(&shape, &mut box3d, false).ok()?;
    // `BRepBndLib::Add` enlarges the box by the shape's tolerance (1e-7 for a
    // milled box); the bbox door answers the exact geometry bounds, not the
    // tolerance envelope.
    box3d.set_gap(0.0);
    let (xmin, ymin, zmin, xmax, ymax, zmax) = box3d.get().ok()?;
    Some([
        DVec3::new(xmin, ymin, zmin),
        DVec3::new(xmax, ymax, zmax),
    ])
}

/// The Thrivima point-in-solid classification: `occt-classify`'s
/// SolidClassifier (the `classify_point` door's Thrivima arm).
pub fn thrivima_classify_point(
    payload: &OcctRustPayload,
    p: DVec3,
    _tol: f64,
) -> Option<crate::PointClass> {
    use occt_classify::brep_class3d::SolidClassifier;
    let shape = compound_or_single(&payload.roots);
    let mut clsf = SolidClassifier::new(&shape).ok()?;
    clsf.perform(&occt_gp::Pnt::new(p.x, p.y, p.z), 1.0e-7).ok()?;
    Some(match clsf.state() {
        occt_topo::State::In => crate::PointClass::In,
        occt_topo::State::On => crate::PointClass::On,
        _ => crate::PointClass::Out,
    })
}

/// The Thrivima edge length: `occt-gprop`'s linear properties over the
/// payload's shape (the `length` door's Thrivima arm).
pub fn thrivima_length(payload: &OcctRustPayload) -> Option<f64> {
    use occt_gprop;
    let shape = compound_or_single(&payload.roots);
    occt_gprop::linear_properties(&shape, false).ok().map(|props| props.mass())
}

/// The Thrivima hollow (MakeThickSolid): `occt-offset`'s
/// MakeThickSolidByJoin over the payload's shape — the closing faces
/// are the faces to remove (the OCCT hollow contract).
pub fn thrivima_hollow(
    payload: &OcctRustPayload,
    closing_faces: &[occt_topo::Face],
    offset: f64,
) -> crate::Result<OcctRustPayload> {
    use occt_offset::api::make_thick_solid::MakeThickSolid;
    use occt_offset::enums::OffsetMode;
    let shape = compound_or_single(&payload.roots);
    let mut op = MakeThickSolid::new();
    op.make_thick_solid_by_join(
        &shape,
        closing_faces,
        offset,
        1.0e-6,
        OffsetMode::Skin,
        false,
        false,
        occt_offset::enums::JoinType::Arc,
        true,
    );
    if !op.is_done() {
        return Err(crate::GeometryError::Failed(
            "thrivima hollow: the engine did not converge".into(),
        ));
    }
    Ok(OcctRustPayload { roots: vec![op.shape().clone()] })
}

/// The Thrivima loft (ThruSections): `occt-brepfill`'s ThruSections over
/// the payload's wires — the loft door's Thrivima arm.
pub fn thrivima_loft(
    wires: &[occt_topo::Wire],
    is_solid: bool,
    ruled: bool,
) -> crate::Result<OcctRustPayload> {
    use occt_brepfill::api::thru_sections::ThruSections;
    let mut ts = ThruSections::new(is_solid, ruled, 1.0e-6);
    ts.check_compatibility(false);
    for wire in wires {
        ts.add_wire(wire);
    }
    ts.build().map_err(|e| {
        crate::GeometryError::Failed(format!("thrivima loft: {e}"))
    })?;
    let shape = ts.shape().clone();
    Ok(OcctRustPayload { roots: vec![shape] })
}

/// The public form of `compound_or_single` (the Body dispatch sites need
/// the compound root for the walk helpers).
pub fn compound_or_single_pub(roots: &[Shape]) -> Shape {
    compound_or_single(roots)
}

/// The roots of a payload (the walk helpers' input).
pub fn shape_roots_of(payload: &OcctRustPayload) -> Vec<Shape> {
    payload.roots.clone()
}

/// The Thrivima extrude (MakePrism): a face/wire shape extruded along
/// `direction` — the profile construction rides the wire builder; this
/// door takes the pre-built shape (the profile features' engine).
pub fn thrivima_extrude(
    profile_shape: &Shape,
    direction: DVec3,
) -> crate::Result<crate::Body> {
    use occt_prim::prism::MakePrism;
    let v = occt_gp::Vec3::new(direction.x, direction.y, direction.z);
    let prism = MakePrism::new(profile_shape, &v, false, true)
        .map_err(|e| crate::GeometryError::Failed(format!("thrivima extrude: {e}")))?;
    let shape = prism.shape;
    Ok(body_from_thrivima(vec![shape]))
}

/// The planar face on a wire's own plane — the `BRepLib_MakeFace(W,
/// OnlyPlane)` port (`occt-brepbuilder2`'s FindSurface form); `NotPlanar`
/// refuses.
pub fn thrivima_face_from_wire(wire: &occt_topo::Wire) -> crate::Result<occt_topo::Face> {
    let (err, face) =
        occt_brepbuilder2::find_surface::make_face_wire(wire, true)
            .map_err(|e| crate::GeometryError::Failed(format!("profile face: {e}")))?;
    let face = face.ok_or_else(|| {
        crate::GeometryError::Failed(format!("profile face: {err:?}"))
    })?;
    Ok(face)
}

/// The Thrivima pipe shell: a closed polygonal profile swept along a
/// polygonal spine (the `BRepOffsetAPIMakePipeShell` port with make_solid
/// semantics — the swept-member construction's Thrivima arm).
pub fn thrivima_pipe_shell(
    profile: &[DVec3],
    spine: &[DVec3],
    make_solid: bool,
) -> crate::Result<OcctRustPayload> {
    thrivima_pipe_shell_guided(profile, spine, None, make_solid)
}

/// The guided form: an optional auxiliary spine (the rail-law station
/// sweep — `NoContact` contact, curvilinear equivalence off — the OCCT
/// add-form's guide semantics).
pub fn thrivima_pipe_shell_guided(
    profile: &[DVec3],
    spine: &[DVec3],
    guide: Option<&[DVec3]>,
    make_solid: bool,
) -> crate::Result<OcctRustPayload> {
    use occt_brepfill::api::make_pipe_shell::MakePipeShell;
    let profile_wire = crate::thrivima_bridge::polygon_wire(profile, true)?;
    let spine_wire = crate::thrivima_bridge::polygon_wire(spine, false)?;
    let mut mk = MakePipeShell::new(&spine_wire);
    mk.add(profile_wire.as_shape(), false, false)
        .map_err(|e| crate::GeometryError::Failed(format!("thrivima pipe shell: {e}")))?;
    if let Some(guide_pts) = guide {
        let guide_wire = crate::thrivima_bridge::polygon_wire(guide_pts, false)?;
        mk.set_mode_auxiliary_spine(&guide_wire, false, occt_brepfill::enums::TypeOfContact::NoContact)
            .map_err(|e| crate::GeometryError::Failed(format!("thrivima pipe shell guide: {e}")))?;
    }
    mk.build()
        .map_err(|e| crate::GeometryError::Failed(format!("thrivima pipe shell: {e}")))?;
    if !mk.is_done() {
        return Err(crate::GeometryError::Failed(
            "thrivima pipe shell: not done".into(),
        ));
    }
    if make_solid && !mk.make_solid().map_err(|e| {
        crate::GeometryError::Failed(format!("thrivima pipe shell: {e}"))
    })? {
        return Err(crate::GeometryError::Failed(
            "thrivima pipe shell: solid failed".into(),
        ));
    }
    Ok(OcctRustPayload { roots: vec![mk.shape().clone()] })
}

/// The Thrivima revolve: a planar meridian face revolved about the axis by
/// `angle_rad` (the `BRepPrimAPI_MakeRevol` port — the revolve feature's
/// Thrivima arm; a full turn answers a solid, a partial turn the lateral
/// shell plus its caps).
pub fn thrivima_revolve_face(
    face: &occt_topo::Face,
    axis_origin: DVec3,
    axis_dir: DVec3,
    angle_rad: f64,
) -> crate::Result<OcctRustPayload> {
    use occt_prim::revol::MakeRevol;
    if !(angle_rad.is_finite() && angle_rad.abs() > 1.0e-12) {
        return Err(crate::GeometryError::Invalid(
            "revolve needs a finite non-zero angle".into(),
        ));
    }
    let ax1 = occt_gp::Ax1::new(
        occt_gp::Pnt::new(axis_origin.x, axis_origin.y, axis_origin.z),
        occt_gp::Dir::new(axis_dir.x, axis_dir.y, axis_dir.z)
            .map_err(|e| crate::GeometryError::Failed(format!("thrivima revolve axis: {e}")))?,
    );
    let revol = MakeRevol::new(face.as_shape(), &ax1, angle_rad, false)
        .map_err(|e| crate::GeometryError::Failed(format!("thrivima revolve: {e}")))?;
    Ok(OcctRustPayload { roots: vec![revol.shape().clone()] })
}

/// The Thrivima revolved WIRE body: the lateral surface of revolution from
/// an open or closed profile wire (the `BRepPrimAPI_MakeRevol` over a wire
/// generator — no caps, the shell sweep).
pub fn thrivima_revolve_wire_body(
    wire: &occt_topo::Wire,
    axis_origin: DVec3,
    axis_dir: DVec3,
    angle_rad: f64,
) -> crate::Result<crate::Body> {
    use occt_prim::revol::MakeRevol;
    if !(angle_rad.is_finite() && angle_rad.abs() > 1.0e-12) {
        return Err(crate::GeometryError::Invalid(
            "revolve needs a finite non-zero angle".into(),
        ));
    }
    let ax1 = occt_gp::Ax1::new(
        occt_gp::Pnt::new(axis_origin.x, axis_origin.y, axis_origin.z),
        occt_gp::Dir::new(axis_dir.x, axis_dir.y, axis_dir.z)
            .map_err(|e| crate::GeometryError::Failed(format!("thrivima revolve axis: {e}")))?,
    );
    let revol = MakeRevol::new(wire.as_shape(), &ax1, angle_rad, false)
        .map_err(|e| crate::GeometryError::Failed(format!("thrivima revolve: {e}")))?;
    Ok(body_from_thrivima(vec![revol.shape().clone()]))
}

/// The Thrivima helix coil sweep: a closed polygonal profile swept along
/// a helical BSpline spine with `occt-brepfill`'s MakePipeShell
/// (make-solid). The helix is about the +Z axis through the origin:
/// diameter `coil_diameter`, `turns` turns rising `pitch` each, starting
/// at `(coil_diameter / 2, 0, 0)`.
pub fn thrivima_coil_sweep(
    profile: &[DVec3],
    coil_diameter: f64,
    pitch: f64,
    turns: f64,
) -> crate::Result<crate::Body> {
    use crate::GeometryError as GE;
    if profile.len() < 3 {
        return Err(GE::Invalid(
            "coil sweep needs a closed profile (>= 3 points)".into(),
        ));
    }
    if !(coil_diameter.is_finite() && coil_diameter > 0.0) {
        return Err(GE::Invalid(
            "coil sweep: the coil diameter must be positive".into(),
        ));
    }
    if !(pitch.is_finite() && pitch > 0.0) {
        return Err(GE::Invalid(
            "coil sweep: the pitch must be positive".into(),
        ));
    }
    if !(turns.is_finite() && turns > 0.0) {
        return Err(GE::Invalid(
            "coil sweep: the turns must be positive".into(),
        ));
    }
    let radius = coil_diameter * 0.5;
    // Eight interpolated stations per turn give a cubic BSpline whose
    // radial error is ~1e-4 relative to the exact helix.
    let n = ((turns * 8.0).ceil() as usize).clamp(8, 2048);
    let mut pts: Vec<occt_gp::Pnt> = Vec::with_capacity(n + 1);
    let mut params: Vec<f64> = Vec::with_capacity(n + 1);
    let tau = std::f64::consts::TAU;
    for k in 0..=n {
        let t = turns * (k as f64) / (n as f64);
        let a = tau * t;
        pts.push(occt_gp::Pnt::new(
            radius * a.cos(),
            radius * a.sin(),
            pitch * t,
        ));
        params.push(k as f64);
    }
    let mut interp =
        occt_approx::interpolate::GeomApiInterpolate::with_parameters(&pts, &params, false, 1.0e-5)
            .map_err(|e| GE::Failed(format!("coil helix: {e}")))?;
    interp
        .perform()
        .map_err(|e| GE::Failed(format!("coil helix: {e}")))?;
    if !interp.is_done() {
        return Err(GE::Failed("coil helix did not build".into()));
    }
    let curve = interp
        .curve()
        .map_err(|e| GE::Failed(format!("coil helix: {e}")))?;
    let hcurve: occt_geom::HCurve = std::sync::Arc::new(occt_geom::Curve::BSpline(curve));
    let builder = occt_topo::Builder;
    let tol = 1.0e-7;
    let edge = builder.make_edge(Some(hcurve), tol);
    let v0 = builder.make_vertex(&pts[0], tol);
    let v1 = builder.make_vertex(&pts[n], tol);
    for (v, orient) in [
        (&v0, occt_topo::Orientation::Forward),
        (&v1, occt_topo::Orientation::Reversed),
    ] {
        let ov = v.clone().oriented(orient);
        builder
            .add(edge.as_shape(), ov.as_shape())
            .map_err(|e| GE::Failed(format!("coil helix edge: {e}")))?;
    }
    let wire = builder.make_wire();
    builder
        .add(wire.as_shape(), edge.as_shape())
        .map_err(|e| GE::Failed(format!("coil helix wire: {e}")))?;
    let profile_wire = crate::thrivima_bridge::polygon_wire(profile, true)?;
    let mut mk = occt_brepfill::api::make_pipe_shell::MakePipeShell::new(&wire);
    mk.add(profile_wire.as_shape(), false, false)
        .map_err(|e| GE::Failed(format!("coil pipe shell: {e}")))?;
    mk.build()
        .map_err(|e| GE::Failed(format!("coil pipe shell: {e}")))?;
    if !mk.is_done() {
        return Err(GE::Failed("coil sweep: pipe shell not done".into()));
    }
    if !mk
        .make_solid()
        .map_err(|e| GE::Failed(format!("coil pipe shell: {e}")))?
    {
        return Err(GE::Failed("coil sweep: pipe shell solid failed".into()));
    }
    Ok(body_from_thrivima(vec![mk.shape().clone()]))
}

/// A Thrivima solid wedge (the BRepPrimAPI_MakeWedge all-fields form),
/// optionally translated to `origin`.
#[allow(clippy::too_many_arguments)]
pub fn thrivima_wedge(
    origin: DVec3,
    dx: f64,
    dy: f64,
    dz: f64,
    xmin: f64,
    zmin: f64,
    xmax: f64,
    zmax: f64,
) -> crate::Result<crate::Body> {
    use occt_prim::api::MakeWedge;
    let mut mk = MakeWedge::new_general(dx, dy, dz, xmin, zmin, xmax, zmax);
    let solid = mk
        .solid()
        .map_err(|e| crate::GeometryError::Failed(format!("wedge: {e}")))?;
    let mut root = solid.into_shape();
    if origin != DVec3::ZERO {
        let trsf = occt_gp::Trsf::translation(&occt_gp::Vec3::new(
            origin.x, origin.y, origin.z,
        ));
        let loc = occt_topo::Location::from_datum(&occt_topo::Datum3D::new(trsf));
        root = root.moved(&loc);
    }
    Ok(body_from_thrivima(vec![root]))
}

/// A Thrivima body holding one B-spline edge through the native curve.
pub fn thrivima_spline_edge_body(
    curve: &crate::geom_math::BSplineCurve3,
) -> crate::Result<crate::Body> {
    use crate::geom_math::CurveEval as _;
    let mut knots: Vec<f64> = Vec::new();
    let mut mults: Vec<i32> = Vec::new();
    for &k in &curve.knots {
        if let (Some(last), Some(mult)) = (knots.last_mut(), mults.last_mut()) {
            if (*last - k).abs() <= 1e-12 {
                *mult += 1;
                continue;
            }
        }
        knots.push(k);
        mults.push(1);
    }
    let weights = if curve.weights.len() == curve.control_points.len() {
        curve.weights.clone()
    } else {
        vec![1.0; curve.control_points.len()]
    };
    let bc = occt_geom::BSplineCurve::new_rational(
        curve
            .control_points
            .iter()
            .map(|p| occt_gp::Pnt::new(p.x, p.y, p.z))
            .collect(),
        weights,
        knots,
        mults,
        curve.degree as i32,
        curve.is_periodic,
        true,
    )
    .map_err(|e| crate::GeometryError::Failed(format!("spline edge curve: {e}")))?;
    let hc: occt_geom::HCurve = std::sync::Arc::new(occt_geom::Curve::BSpline(bc));
    let builder = occt_topo::Builder;
    let tol = 1.0e-7;
    let edge = builder.make_edge(Some(hc), tol);
    let range = curve.default_domain();
    let q0 = curve.point_at(range[0]);
    let q1 = curve.point_at(range[1]);
    let v0 = builder.make_vertex(&occt_gp::Pnt::new(q0.x, q0.y, q0.z), tol);
    let v1 = builder.make_vertex(&occt_gp::Pnt::new(q1.x, q1.y, q1.z), tol);
    for (v, orient) in [
        (&v0, occt_topo::Orientation::Forward),
        (&v1, occt_topo::Orientation::Reversed),
    ] {
        let ov = v.clone().oriented(orient);
        builder
            .add(edge.as_shape(), ov.as_shape())
            .map_err(|e| crate::GeometryError::Failed(format!("spline edge vertices: {e}")))?;
    }
    Ok(body_from_thrivima(vec![edge.into()]))
}

/// Parse OCCT ASCII BREP text through the Thrivima reader.
pub fn thrivima_import_brep(text: &str) -> crate::Result<crate::Body> {
    let read = occt_topo::brep_tools::read(text)
        .map_err(|e| crate::GeometryError::Failed(format!("occt ascii import: {e}")))?;
    Ok(body_from_thrivima(vec![read.shape]))
}
