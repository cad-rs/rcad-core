//! The SolidCore display tessellation — the second backend's arm of the
//! `Body::tessellate` door (the [`crate::occt`] pattern, B-类 per the
//! boundary rules). The SMLib port ships the machinery
//! (`query::tess`: the `SurfaceTessDriver`, the trimmed-surface
//! `TessSrfCache` with boundary implantation and face containment) but no
//! display pipeline; this module assembles it per face:
//!
//! 1. the face's UV trim curves (`trimming_tools::create_uv_trim_curves`),
//! 2. the boundary as a `PolyBrep` of UV polylines (each loop's edge uses'
//!    UV trim curves sampled and oriented per edge-use direction — the
//!    `edge_uv_extremes` convention; the poly points ride (u, v, 0), the
//!    form `implant_uv_segment` reads), kept as the trim RINGS the
//!    emission classifies against,
//! 3. `TessSrfCache::build_tree`: subdivision to the driver tolerances,
//!    UV-segment implantation, face-containment marking,
//! 4. the Inside/OnBoundary leaves emitted as triangles, normals from
//!    Su x Sv flipped for an Opposite material face use (the SMLib rule:
//!    a Same face use's normal is the surface normal, which the material
//!    region's outward side honors). A boundary leaf emits only geometry
//!    inside the face: it refines (midpoint split) while any corner sits
//!    outside the trim rings, and the residue snaps its outside corners
//!    onto the nearest ring point — the cap-disk probe showed a full
//!    boundary quad would emit corners outside the disk (the plane's
//!    parametric square reaches 5.5*sqrt(2) while the disk is r = 5).
//!
//! The tolerances map from the shared `IMeshToolsParameters` set (the
//! `TessellationOptions` alias): linear deflection -> chord height
//! (cache + driver), angular deflection (radians) -> angle tolerance,
//! `min_size` -> smallest element side (the negative OCCT auto form passes
//! as the ignored zero). The boundary sampling chord is the deflection in
//! UV units — a display-grade approximation (parameter-space measure).

use solidcore::geom::attribute::ObjectKey;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::tree::{NodeClass, NodeData};
use solidcore::math::{Point2, Point3};
use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
use solidcore::query::api_queries as q;
use solidcore::query::poly::PolyBrep;
use solidcore::query::tess::{SurfaceTessDriver, SurfaceTessDriverOptions, TessSrfCache};
use solidcore::surface::surface::Surface;
use solidcore::surface::surface_cache::p1::SurfaceCacheOptions;
use solidcore::topology::edgeuse::p1 as eu1;
use solidcore::topology::face::p2 as face_p2;
use solidcore::topology::loopuse as lu1;
use solidcore::topology::trimming_tools;
use solidcore::Kernel;

/// The zone tolerance of the boundary poly B-rep (the crate-test form).
const ZONE_TOL: f64 = 1e-6;

/// How deep a trim-straddling leaf refines before its outside corners snap
/// to the trim rings (the boundary teeth are then bounded by the leaf size
/// at this depth).
const MAX_REFINE_DEPTH: u8 = 4;

/// The per-face material face use: the (orientation, loop uses) of the
/// face use that belongs to a non-void region's shell — the same
/// material-side rule the dump walk groups faces by. `None` when no
/// material face use exists (a detached face).
fn material_faceuse(
    b: &solidcore::Brep,
    fid: solidcore::FaceId,
) -> Option<(OrientType, Vec<solidcore::topology::LoopuseId>)> {
    for r in solidcore::topology::brep::p1::regions(b, None).ok()? {
        let region = b.region(r).ok()?;
        if region.is_void() != 0 {
            continue;
        }
        for shell in &region.shells {
            let shell = b.shell(*shell).ok()?;
            for fu in shell.get_faceuses().ok()? {
                let use_ = b.faceuse(fu).ok()?;
                if use_.face == Some(fid) {
                    return Some((use_.orientation, use_.loopuses.clone()));
                }
            }
        }
    }
    None
}

/// One loop's UV boundary ring: the loop's edge uses' UV trim curves
/// sampled (the deflection chord in UV units, at least one segment) and
/// concatenated in loop order, reversed for an Opposite edge use (the
/// `edge_uv_extremes` convention — the curve is stored on the Same mate).
fn loop_uv_ring(
    b: &solidcore::Brep,
    k: &Kernel,
    lu: solidcore::topology::LoopuseId,
    chord_uv: f64,
    ang_tol_deg: f64,
) -> Result<Vec<Point2>, String> {
    let eus = lu1::edgeuses(b, lu, None, None).map_err(|e| e.to_string())?;
    let mut ring: Vec<Point2> = Vec::new();
    for eu in eus {
        let (curve, _holder) = eu1::uv_trim_curve(b, eu).map_err(|e| e.to_string())?;
        let Some(c) = curve else {
            // No UV trim curve: implanting the rest would close the loop
            // wrongly — the face is not tessellatable honestly. Answer the
            // gap (the caller decides skip vs report).
            return Err(format!("edge use without UV trim curve in loop {lu:?}"));
        };
        let interval: Extent1d = c.natural_interval();
        let tess = c
            .tessellate(k, &interval, chord_uv, ang_tol_deg, 1)
            .map_err(|e| e.to_string())?;
        let mut pts: Vec<Point2> = tess.points.iter().map(|p| Point2::new(p.x, p.y)).collect();
        if eu1::orientation(b, eu).map_err(|e| e.to_string())? == OrientType::Opposite {
            pts.reverse();
        }
        if let Some(last) = ring.last() {
            if pts
                .first()
                .is_some_and(|p| (p.x - last.x).abs() < 1e-9 && (p.y - last.y).abs() < 1e-9)
            {
                pts.remove(0);
            }
        }
        ring.extend(pts);
    }
    Ok(ring)
}

/// The surface outward normal at `uv` for a face whose material face use
/// carries `orientation` (Same: the surface normal is outward; Opposite:
/// flipped — the SMLib face-use rule).
fn outward_normal(k: &Kernel, surface: &Surface, uv: Point2, opposite: bool) -> Option<[f32; 3]> {
    let (_p, su, sv) = surface.evaluate_1st_derivatives(k, uv, true, true).ok()?;
    let n = su.cross(sv);
    let n = if opposite { -n } else { n };
    let len = n.length();
    if !(n.x.is_finite() && n.y.is_finite() && n.z.is_finite()) || len < 1e-12 {
        return None;
    }
    Some([(n.x / len) as f32, (n.y / len) as f32, (n.z / len) as f32])
}

/// The even-odd ray cast of `p` against one UV ring.
fn inside_ring(ring: &[Point2], p: Point2) -> bool {
    let mut inside = false;
    let n = ring.len();
    for (i, a) in ring.iter().enumerate() {
        let b2 = ring[(i + 1) % n];
        if ((a.y > p.y) != (b2.y > p.y))
            && p.x < (b2.x - a.x) * (p.y - a.y) / (b2.y - a.y) + a.x
        {
            inside = !inside;
        }
    }
    inside
}

/// Point in the face's trim region: odd count over the rings (outer + holes),
/// with the ring boundary itself counting as inside — leaf corners sit ON the
/// rings for a trim that bounds the whole domain (the box faces, the
/// cylinder's rims), and a raw ray cast flips on them, exploding the
/// refinement over the entire face (the first probe: 195k nodes). The band
/// is relative to each ring's own extent.
fn on_ring(ring: &[Point2], p: Point2, tol: f64) -> bool {
    let n = ring.len();
    for (i, a) in ring.iter().enumerate() {
        let b2 = ring[(i + 1) % n];
        let ab = (b2.x - a.x, b2.y - a.y);
        let ab2 = ab.0 * ab.0 + ab.1 * ab.1;
        let t = if ab2 < 1e-30 {
            0.0
        } else {
            (((p.x - a.x) * ab.0 + (p.y - a.y) * ab.1) / ab2).clamp(0.0, 1.0)
        };
        let q = (a.x + t * ab.0 - p.x, a.y + t * ab.1 - p.y);
        if q.0 * q.0 + q.1 * q.1 <= tol * tol {
            return true;
        }
    }
    false
}

fn inside_trim(rings: &[Vec<Point2>], p: Point2) -> bool {
    for ring in rings {
        // The band: a millionth of the ring's bbox diagonal.
        let (mut lo, mut hi) = (Point2::new(f64::INFINITY, f64::INFINITY), Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
        for q in ring {
            lo.x = lo.x.min(q.x);
            lo.y = lo.y.min(q.y);
            hi.x = hi.x.max(q.x);
            hi.y = hi.y.max(q.y);
        }
        let diag = ((hi.x - lo.x).powi(2) + (hi.y - lo.y).powi(2)).sqrt();
        let tol = diag * 1e-6 + 1e-15;
        if on_ring(ring, p, tol) {
            return true;
        }
    }
    rings.iter().filter(|r| inside_ring(r, p)).count() % 2 == 1
}

/// The nearest point on any ring (the snap target of an outside corner).
fn snap_to_rings(rings: &[Vec<Point2>], p: Point2) -> Point2 {
    let mut best = (f64::INFINITY, p);
    for ring in rings {
        let n = ring.len();
        for (i, a) in ring.iter().enumerate() {
            let b2 = ring[(i + 1) % n];
            let ab = (b2.x - a.x, b2.y - a.y);
            let ab2 = ab.0 * ab.0 + ab.1 * ab.1;
            let t = if ab2 < 1e-30 {
                0.0
            } else {
                (((p.x - a.x) * ab.0 + (p.y - a.y) * ab.1) / ab2).clamp(0.0, 1.0)
            };
            let q = Point2::new(a.x + t * ab.0, a.y + t * ab.1);
            let d = (q.x - p.x) * (q.x - p.x) + (q.y - p.y) * (q.y - p.y);
            if d < best.0 {
                best = (d, q);
            }
        }
    }
    best.1
}

/// Evaluates one UV point into a mesh node (position + outward normal).
fn push_node(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    opposite: bool,
    mesh: &mut crate::display_mesh::Tessellation,
) -> Result<u32, String> {
    let (p, _su, _sv) = surface
        .evaluate_1st_derivatives(k, uv, true, true)
        .map_err(|e| e.to_string())?;
    let base = mesh.nodes.len() as u32;
    mesh.nodes.push([p.x as f32, p.y as f32, p.z as f32]);
    let n = outward_normal(k, surface, uv, opposite).ok_or("the tess node has no finite normal")?;
    mesh.normals.push(n);
    // The surface parameter at this node IS the texture coordinate (the
    // same UV the trim rings live in), so the display mesh carries it.
    mesh.uvs.push([uv.x as f32, uv.y as f32]);
    Ok(base)
}

/// Emits one leaf quad's two triangles (wound to the face-use normal).
fn emit_quad(
    quad: [u32; 4],
    opposite: bool,
    mesh: &mut crate::display_mesh::Tessellation,
) {
    // The quad corners are (u0v0, u1v0, u1v1, u0v1); Su x Sv is the
    // unflipped surface normal, so the (0,1,2)(0,2,3) winding faces the
    // surface normal. An Opposite face use flips both.
    if opposite {
        mesh.indices.extend_from_slice(&[quad[0], quad[2], quad[1]]);
        mesh.indices.extend_from_slice(&[quad[0], quad[3], quad[2]]);
    } else {
        mesh.indices.extend_from_slice(&[quad[0], quad[1], quad[2]]);
        mesh.indices.extend_from_slice(&[quad[0], quad[2], quad[3]]);
    }
}

/// One leaf's honest emission (see the module docs, item 4): fully-inside
/// quads emit as-is; a straddler refines by midpoint split until its
/// sub-quads separate or `MAX_REFINE_DEPTH` is reached, and the residue
/// snaps its outside corners onto the trim rings.
#[allow(clippy::too_many_lines)]
fn emit_refined_leaf(
    k: &Kernel,
    surface: &Surface,
    rings: &[Vec<Point2>],
    opposite: bool,
    mesh: &mut crate::display_mesh::Tessellation,
    (u0, u1): (f64, f64),
    (v0, v1): (f64, f64),
    depth: u8,
) -> Result<(), String> {
    let corners = [
        Point2::new(u0, v0),
        Point2::new(u1, v0),
        Point2::new(u1, v1),
        Point2::new(u0, v1),
    ];
    let inside: [bool; 4] = corners.map(|c| inside_trim(rings, c));
    if inside.iter().all(|&i| i) {
        let mut quad = [0u32; 4];
        for (i, uvc) in corners.iter().enumerate() {
            quad[i] = push_node(k, surface, *uvc, opposite, mesh)?;
        }
        emit_quad(quad, opposite, mesh);
        return Ok(());
    }
    if inside.iter().all(|&i| !i) {
        return Ok(());
    }
    if depth < MAX_REFINE_DEPTH {
        let (um, vm) = ((u0 + u1) * 0.5, (v0 + v1) * 0.5);
        let sub = [
            ((u0, um), (v0, vm)),
            ((um, u1), (v0, vm)),
            ((um, u1), (vm, v1)),
            ((u0, um), (vm, v1)),
        ];
        for ((ua, ub), (va, vb)) in sub {
            // A child fully outside its straddling parent is impossible for
            // a convex quad split, but the ring test is per-corner: skip a
            // fully-outside child cheaply.
            let probe = Point2::new((ua + ub) * 0.5, (va + vb) * 0.5);
            if !inside_trim(rings, probe)
                && !inside_trim(rings, Point2::new(ua, va))
                && !inside_trim(rings, Point2::new(ub, vb))
                && !inside_trim(rings, Point2::new(ua, vb))
                && !inside_trim(rings, Point2::new(ub, va))
            {
                continue;
            }
            emit_refined_leaf(k, surface, rings, opposite, mesh, (ua, ub), (va, vb), depth + 1)?;
        }
        return Ok(());
    }
    // The residue: outside corners snap onto the rings (the geometry stays
    // on the face boundary; degenerate quads drop).
    let snapped: [Point2; 4] = corners
        .iter()
        .zip(inside)
        .map(|(c, ins)| if ins { *c } else { snap_to_rings(rings, *c) })
        .collect::<Vec<_>>()
        .try_into()
        .expect("four corners");
    let distinct = (0..4)
        .all(|i| {
            let a = snapped[i];
            let b = snapped[(i + 1) % 4];
            (a.x - b.x).abs() > 1e-12 || (a.y - b.y).abs() > 1e-12
        });
    if !distinct {
        return Ok(());
    }
    let mut quad = [0u32; 4];
    for (i, uvc) in snapped.iter().enumerate() {
        quad[i] = push_node(k, surface, *uvc, opposite, mesh)?;
    }
    emit_quad(quad, opposite, mesh);
    Ok(())
}

/// The display tessellation of a SolidCore brep (see the module docs).
pub(crate) fn tessellate(
    b: &mut solidcore::Brep,
    options: &crate::display_mesh::TessellationOptions,
) -> Result<crate::display_mesh::Tessellation, String> {
    // The empty boolean result has no geometry: the empty display mesh IS
    // the honest answer (zero triangles on a zero-material body).
    if crate::solidcore::is_empty_result(b) {
        return Ok(crate::display_mesh::Tessellation {
            nodes: Vec::new(),
            indices: Vec::new(),
            line_indices: Vec::new(),
            seam_line_indices: Vec::new(),
            normals: Vec::new(),
            uvs: Vec::new(),
            face_ranges: Vec::new(),
        });
    }
    let mut k = Kernel::default();
    let deflection = options.deflection;
    let angle_deg = options.angle.to_degrees();
    let min_side = if options.min_size > 0.0 { options.min_size } else { 0.0 };
    let driver = SurfaceTessDriver::new(SurfaceTessDriverOptions {
        chord_height: deflection,
        ang_tol_deg: angle_deg,
        max_edge_length_3d: 0.0,
        min_edge_length_3d: min_side,
        min_edge_length_ratio_uv: 0.001,
        max_aspect_ratio: 0.0,
    });
    let cache_opts = SurfaceCacheOptions {
        chord_height_tolerance: deflection,
        ang_tol_rad: options.angle,
        max_side_length_3d: 0.0,
        min_side_length_3d: min_side,
        min_side_length_ratio_uv: 0.001,
        aspect_ratio_3d: 0.0,
    };

    let mut mesh = crate::display_mesh::Tessellation {
        nodes: Vec::new(),
        indices: Vec::new(),
        line_indices: Vec::new(),
        seam_line_indices: Vec::new(),
        normals: Vec::new(),
        uvs: Vec::new(),
        face_ranges: Vec::new(),
    };

    for fid in q::get_faces(b).map_err(|e| e.to_string())? {
        let range_start = mesh.indices.len();
        let served = tessellate_face(b, &mut k, fid, &driver, &cache_opts, &mut mesh);
        if let Err(e) = served {
            // A face the pipeline cannot serve honestly fails the whole
            // mesh (never partial/wrong geometry); the caller discards it.
            let _ = range_start;
            return Err(format!("face {fid:?}: {e}"));
        }
        mesh.face_ranges.push(range_start..mesh.indices.len());
    }

    // The topology edges as polylines (the `api_brep` door over the same
    // angle tolerance): the line list rides the same node buffer, after
    // the face triangles (the pick ranges cover `indices` only). An edge
    // whose tessellation failed contributes nothing (the upstream
    // per-edge zero count), `complete` stays informational.
    let boundary = solidcore::boolean::api_brep::tessellate_boundaries(&k, b, angle_deg)
        .map_err(|e| format!("tessellate_boundaries: {e}"))?;
    let mut cursor = 0usize;
    for &count in &boundary.vertex_counts {
        if count >= 2 {
            let mut prev: Option<u32> = None;
            for pt in &boundary.points[cursor..cursor + count] {
                let idx = mesh.nodes.len() as u32;
                mesh.nodes.push([pt.x as f32, pt.y as f32, pt.z as f32]);
                // A polyline node carries no smooth normal (the renderer's
                // zero-normal form) and no UV (zero placeholder).
                mesh.normals.push([0.0; 3]);
                mesh.uvs.push([0.0; 2]);
                if let Some(p) = prev {
                    mesh.line_indices.extend_from_slice(&[p, idx]);
                }
                prev = Some(idx);
            }
        }
        cursor += count;
    }

    Ok(mesh)
}

/// The per-edge line-index ranges of a SolidCore body's boundary polylines
/// (the scene pick's edge index -> line range). The ranges follow the same
/// `tessellate_boundaries` order the display tessellation pushes lines in.
pub(crate) fn edge_line_ranges(
    b: &solidcore::Brep,
    options: &crate::display_mesh::TessellationOptions,
) -> Result<std::collections::BTreeMap<usize, std::ops::Range<usize>>, String> {
    let k = Kernel::default();
    let boundary = solidcore::boolean::api_brep::tessellate_boundaries(
        &k,
        b,
        options.angle.to_degrees(),
    )
    .map_err(|e| format!("tessellate_boundaries: {e}"))?;
    let mut edges = std::collections::BTreeMap::new();
    let mut offset = 0usize;
    for (index, &count) in boundary.vertex_counts.iter().enumerate() {
        if count >= 2 {
            let len = 2 * (count - 1);
            edges.insert(index, offset..offset + len);
            offset += len;
        }
    }
    Ok(edges)
}

/// One face into the mesh (the per-face pipeline of the module docs).
fn tessellate_face(
    b: &mut solidcore::Brep,
    k: &mut Kernel,
    fid: solidcore::FaceId,
    driver: &SurfaceTessDriver,
    cache_opts: &SurfaceCacheOptions,
    mesh: &mut crate::display_mesh::Tessellation,
) -> Result<(), String> {
    let deflection = cache_opts.chord_height_tolerance;
    let angle_deg = cache_opts.ang_tol_rad.to_degrees();
    let Some(surface) = face_p2::surface(b, fid)
        .map_err(|e| e.to_string())?
        .map(|s| s.clone_for_evaluation().map_err(|e| e.to_string()))
        .transpose()?
    else {
        return Err("the face has no surface".into());
    };
    // The boundary implantation needs the UV trim curves.
    trimming_tools::create_uv_trim_curves(k, b, fid)
        .map_err(|e| format!("create_uv_trim_curves: {e}"))?;
    let Some((orientation, loopuses)) = material_faceuse(b, fid) else {
        return Err("the face has no material face use".into());
    };
    let opposite = orientation == OrientType::Opposite;

    // The face's boundary as a UV poly B-rep; the rings stay for the
    // emission's trim classification.
    let mut poly = PolyBrep::new(k, ZONE_TOL);
    let region = poly.add_region().map_err(|e| e.to_string())?;
    let shell = poly.add_shell(region).map_err(|e| e.to_string())?;
    let pface = poly
        .add_face(k, shell, ZONE_TOL, None)
        .map_err(|e| e.to_string())?;
    let mut rings: Vec<Vec<Point2>> = Vec::new();
    for lu in &loopuses {
        let ring = loop_uv_ring(b, k, *lu, deflection, angle_deg)?;
        if ring.len() < 3 {
            continue;
        }
        let lp = poly.start_poly_edge_loop(pface).map_err(|e| e.to_string())?;
        for (i, p) in ring.iter().enumerate() {
            let nxt = ring[(i + 1) % ring.len()];
            let start = Point3::new(p.x, p.y, 0.0);
            let end = Point3::new(nxt.x, nxt.y, 0.0);
            let v = poly.add_vertex(k, start, ZONE_TOL).map_err(|e| e.to_string())?;
            poly.add_poly_edge(k, lp, ZONE_TOL, start, end, v)
                .map_err(|e| e.to_string())?;
        }
        poly.finish_poly_edge_loop(lp).map_err(|e| e.to_string())?;
        rings.push(ring);
    }

    let mut cache = TessSrfCache::new(
        ObjectKey(u64::from(fid.index())),
        surface.clone_for_evaluation().map_err(|e| e.to_string())?,
        (!rings.is_empty()).then_some(poly),
        Some(*driver),
        *cache_opts,
    );
    cache.build_tree(k).map_err(|e| e.to_string())?;

    // The leaves: Inside/OnBoundary UV quads through the honest emission.
    let tree = cache.base().tree().ok_or("the tess cache built no tree")?;
    let mut stack = vec![tree.top_node().ok_or("the tess tree has no top node")?];
    while let Some(id) = stack.pop() {
        let node = &tree.nodes()[id.0];
        if let Some(c) = node.child1 {
            stack.push(c);
        }
        if let Some(c) = node.child2 {
            stack.push(c);
        }
        if node.child1.is_some() || node.child2.is_some() {
            continue;
        }
        let class = match &node.data {
            NodeData::Surface(a) => a.node_class,
            _ => NodeClass::Unknown,
        };
        if !matches!(class, NodeClass::Inside | NodeClass::OnBoundary) {
            continue;
        }
        let uv = cache.base().aux(id).map_err(|e| e.to_string())?.uv_domain;
        emit_refined_leaf(
            k,
            &surface,
            &rings,
            opposite,
            mesh,
            (uv.u_interval().min(), uv.u_interval().max()),
            (uv.v_interval().min(), uv.v_interval().max()),
            0,
        )?;
    }
    Ok(())
}
