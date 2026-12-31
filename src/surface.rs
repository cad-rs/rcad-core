//! Surface-domain operations on `Body` (surface-body architecture card,
//! wave 1): thicken (S1) — give a surface body (an open shell or a lone
//! face) thickness, answering a single solid — and knit (S2) — sew a set
//! of surface bodies into a single shell body.  `offset_surface` (S2) is the
//! third: it swaps every face's surface for an `Offset { basis, distance }`
//! copy and rebuilds the boundary on the offset surfaces (a shared edge
//! merges where the adjacent faces lift it alike and splits across a sharp
//! edge).
//!
//! The thicken kernel seam is the simple-offset path
//! (`BRepOffsetAPI_MakeThickSolid::MakeThickSolidBySimple` →
//! `BRepOffset_MakeSimpleOffset` with the build-solid flag): it offsets the
//! faces, builds wall faces at the free boundary, requires the resulting
//! shell to be closed, and solidifies. The join-based path hollow uses
//! cannot cap an open boundary (its quilt stage is gated on the closing-face
//! list being non-empty — the kernel verdict in the architecture card).
//!
//! The knit kernel seam is `crate::modeling::sew_shells` (the canonical
//! BRepBuilderAPISewing facade): it merges the faces
//! of every input into one shell, stitching near-coincident edges and keeping
//! each face's surface, 3D edge curves, and pcurve representations.

use crate::{
    guard, Body, GeometryError, ProfileSegment,
    Result,
};

/// The Thrivima reverse-faces lane: rebuild the root topology with the
/// selected face occurrences' orientations toggled (empty = every face).
/// The input body is untouched (new container shapes over the shared face
/// geometry).
fn reverse_faces_thrivima(
    body: &Body,
    face_indices: &[usize],
) -> Result<Body> {
    use occt_topo::Shape;
    let roots = body.thrivima_roots();
    let occ = body.occurrences()?;
    let selected: Option<std::collections::HashSet<usize>> = if face_indices.is_empty() {
        None
    } else {
        let mut set = std::collections::HashSet::new();
        for &ordinal in face_indices {
            let fo = occ.faces.get(ordinal).ok_or_else(|| {
                GeometryError::Invalid(format!(
                    "reverse_faces: face occurrence {ordinal} does not exist (the body has {} faces)",
                    occ.faces.len()
                ))
            })?;
            let Some((fs, _)) = crate::thrivima_bridge::thrivima_nth_occurrence(&roots, fo.tshape_idx)
            else {
                return Err(GeometryError::Invalid(
                    "reverse_faces: the face occurrence could not be resolved".into(),
                ));
            };
            set.insert(fs.tshape_addr());
        }
        Some(set)
    };
    fn flip(
        shape: &Shape,
        selected: &Option<std::collections::HashSet<usize>>,
    ) -> std::result::Result<Shape, GeometryError> {
        use occt_topo::{Builder, ShapeEnum};
        let want = |s: &Shape| match selected {
            None => true,
            Some(set) => set.contains(&s.tshape_addr()),
        };
        match shape.shape_type() {
            ShapeEnum::Face => Ok(if want(shape) {
                shape.reversed()
            } else {
                shape.clone()
            }),
            ShapeEnum::Shell | ShapeEnum::Solid | ShapeEnum::Compound | ShapeEnum::Wire => {
                let builder = Builder;
                let new_shape = match shape.shape_type() {
                    ShapeEnum::Shell => builder.make_shell().into_shape(),
                    ShapeEnum::Solid => builder.make_solid().into_shape(),
                    ShapeEnum::Compound => builder.make_compound().into_shape(),
                    ShapeEnum::Wire => builder.make_wire().into_shape(),
                    _ => unreachable!(),
                };
                for c in crate::thrivima_bridge::shape_children(shape) {
                    let fc = flip(&c, selected)?;
                    builder
                        .add(&new_shape, &fc)
                        .map_err(|e| GeometryError::Failed(format!("reverse_faces: {e}")))?;
                }
                new_shape.set_closed(shape.closed());
                Ok(new_shape.located(shape.location().clone()))
            }
            _ => Ok(shape.clone()),
        }
    }
    let mut out_roots = Vec::with_capacity(roots.len());
    for root in &roots {
        out_roots.push(flip(root, &selected)?);
    }
    Ok(crate::occt_payload::body_from_thrivima(out_roots))
}

impl Body {
    /// Thicken a SURFACE body by `thickness` along its surface normals,
    /// answering a single solid.
    ///
    /// Gates: the input must carry no solids (shelling a solid is
    /// [`Body::hollow`]'s job); the thickness must be finite and non-zero;
    /// the result must be one solid of positive volume (a shell carries zero
    /// volume, so hollow's `v1 < v0` gate does not apply here).
    ///
    /// Known kernel gap (filed): the simple-offset path answers a
    /// zero-measure solid for a NEGATIVE offset against a face whose normal
    /// runs with the offset — the sign that thickens "into" the normal side.
    /// The positive side is exact; the negative side surfaces as a structured
    /// error until the translation carries the OCCT sign handling.
    pub fn thicken(&self, thickness: f64) -> Result<Body> {
        self.thicken_impl(thickness, false)
    }

    /// Thicken a SURFACE body symmetrically: half the thickness on each
    /// side of the surface (the SolidCore `thicken(..., symmetric = true)`
    /// counterpart). `thickness` is a positive magnitude.
    pub fn thicken_symmetric(&self, thickness: f64) -> Result<Body> {
        if !thickness.is_finite() || thickness <= 0.0 {
            return Err(GeometryError::Invalid(
                "symmetric thicken needs a positive finite thickness".into(),
            ));
        }
        self.thicken_impl(thickness, true)
    }

    fn thicken_impl(&self, thickness: f64, symmetric: bool) -> Result<Body> {
        if !thickness.is_finite() || thickness == 0.0 {
            return Err(GeometryError::Invalid(
                "thicken needs a finite non-zero thickness".into(),
            ));
        }
        if self.nb_solids() > 0 {
            return Err(GeometryError::Invalid(
                "thicken consumes a surface body (an open shell or a lone face); this body carries solids — use hollow to shell it".into(),
            ));
        }
        if self.is_occt_rust() {
            return crate::thrivima_surface::thicken(self, thickness, symmetric);
        }
        Err(GeometryError::BackendUnsupported(
            "thicken: the body's backend is not supported".into(),
        ))
    }

    /// Offset every face's surface by `distance` along the face's OUTWARD
    /// normal, answering a new body (surface-body architecture card, wave 1,
    /// S2). A thin wrapper over [`Body::offset_faces`] with an empty pick.
    ///
    /// The exchange is the payload swap plus a boundary rebuild: each face's
    /// `TFaceData.surface` becomes `Offset { basis, sign * distance }`, where
    /// `sign` is the face occurrence's cumulative orientation (a REVERSED
    /// occurrence looks at the back of the stored surface, so its outward
    /// normal is the negated surface normal), and then every boundary edge's
    /// 3D curve is lifted onto that offset surface ([`lift_offset_curve`]).
    /// An offset surface preserves its basis UV parameterization, so the
    /// stored pcurves stay valid and still index the offset geometry: a plane
    /// offset is congruent (same area), a cylinder offset radius
    /// `r -> r + distance` over height `h` integrates
    /// `2*pi*(r + distance)*h`.
    ///
    /// The rebuild merges a shared edge whose adjacent faces lift it to the
    /// same curve (a smooth chain keeps one edge) and splits it where they
    /// differ (a sharp edge comes apart, one edge per face) — SolidCraft's
    /// `verts` / `edges` caches.  A face whose boundary cannot be lifted keeps
    /// its original edges.
    ///
    /// Gates: the distance must be finite and non-zero; the body must carry
    /// at least one face; every face must carry a surface (otherwise the
    /// exchange cannot apply and the operation reports a structured error).
    pub fn offset_surface(&self, distance: f64) -> Result<Body> {
        self.offset_faces(&[], distance)
    }

    /// Offset a CLOSED SOLID along its faces' outward normals into a new
    /// closed solid: positive grows, negative shrinks. SolidCore rides
    /// `solidcore_ops::offset::offset_solid`; the OCCT chain rides
    /// `BRepOffsetAPI_MakeOffsetShape::PerformByJoin` with the sharp
    /// intersection join (convex edges extended until the moved faces meet).
    /// The input body is untouched.
    ///
    /// Gates: a finite non-zero distance under 1e6, and a body carrying at
    /// least one solid. The result must still be a non-empty solid with a
    /// positive finite volume.
    pub fn offset_solid(&self, distance: f64) -> Result<Body> {
        self.offset_solid_with_join(distance, false)
    }

    /// [`Body::offset_solid`] with rounded convex edges (`round = true`).
    pub fn offset_solid_with_join(&self, distance: f64, round: bool) -> Result<Body> {
        if !distance.is_finite() || distance == 0.0 || distance.abs() >= 1e6 {
            return Err(GeometryError::Invalid(
                "offset_solid needs a finite non-zero distance under 1e6".into(),
            ));
        }
        if self.nb_solids() == 0 {
            return Err(GeometryError::Invalid(
                "offset_solid consumes a solid body".into(),
            ));
        }
        if self.is_solidcore() {
            return crate::solidcore::offset_solid_on_with_round(self, distance, round);
        }
        if self.is_occt_rust() {
            // The Thrivima arm: the occt-offset MakeOffsetShape port
            // (perform_by_join — the same BRepOffsetAPI_MakeOffsetShape
            // call the OCCT arm runs).
            let roots = self.thrivima_roots();
            let Some(root) = roots.last().cloned() else {
                return Err(GeometryError::Invalid("offset_solid on an empty shape".into()));
            };
            let root = if matches!(
                root.shape_type(),
                occt_topo::ShapeEnum::Compound | occt_topo::ShapeEnum::CompSolid
            ) {
                crate::thrivima_bridge::solid_shapes(&root)
                    .into_iter()
                    .next()
                    .unwrap_or(root)
            } else {
                root
            };
            let result = guard("offset_solid", || {
                use occt_offset::api::make_offset_shape::MakeOffsetShape;
                use occt_offset::enums::{JoinType, OffsetMode};
                let mut mk = MakeOffsetShape::new();
                mk.perform_by_join(
                    &root,
                    distance,
                    1.0e-6,
                    OffsetMode::Skin,
                    false,
                    false,
                    if round { JoinType::Arc } else { JoinType::Intersection },
                    false,
                );
                if !mk.is_done() {
                    return Err(GeometryError::Failed(
                        "offset_solid did not build (IsDone false)".into(),
                    ));
                }
                Ok(mk.shape().clone())
            })?;
            let out = crate::occt_payload::body_from_thrivima(vec![result]);
            if out.nb_solids() == 0 {
                return Err(GeometryError::Failed(
                    "offset_solid produced no solid".into(),
                ));
            }
            let volume = out.volume();
            if !volume.is_finite() || volume <= 0.0 {
                return Err(GeometryError::Failed(format!(
                    "offset_solid produced an invalid solid volume {volume}"
                )));
            }
            return Ok(out);
        }
        Err(GeometryError::BackendUnsupported(
            "offset_solid: the body's backend is not supported".into(),
        ))
    }

    /// Offset a SUBSET of a body's faces along their own outward normals into
    /// a NEW body carrying ONLY those faces (SolidCraft's `surface.offset`
    /// with picked faces; the source body is untouched). `ordinals` address
    /// the body's face OCCURRENCE order (the document layer's convention); an
    /// empty slice offsets every face, which is exactly
    /// [`Body::offset_surface`].
    ///
    /// When the picked faces CLOSE UP (the extracted shell is closed) the
    /// result is promoted to a SOLID, matching SolidCraft's
    /// `ShellCondition::Closed` -> `Solid::try_new`; an open pick stays a
    /// shell body. The closed test is OCCT `BRep_Tool::IsClosed(S)` over the
    /// extracted shell.
    ///
    /// Gates: the distance must be finite and non-zero; the body must carry
    /// at least one face; every slot must name a Face TShape; every picked
    /// face must carry a surface; the result must carry at least one face.
    pub fn offset_faces(&self, slots: &[usize], distance: f64) -> Result<Body> {
        if !distance.is_finite() || distance == 0.0 {
            return Err(GeometryError::Invalid(
                "offset_faces needs a finite non-zero distance".into(),
            ));
        }
        if self.face_count() == 0 {
            return Err(GeometryError::Invalid(
                "offset_faces needs a body carrying at least one face".into(),
            ));
        }
        if self.is_occt_rust() {
            return crate::thrivima_offset::offset_faces(self, slots, distance);
        }
        Err(GeometryError::BackendUnsupported(
            "offset_faces: the body's backend is not supported".into(),
        ))
    }

    /// Turn a SURFACE body's faces over (SolidCraft `surface.reverse_normal`):
    /// every face occurrence flips its orientation, so the shell's normals
    /// point the other way. A solid is refused — its faces already face out.
    ///
    /// Gates: the body must carry no solids and at least one face. The result
    /// is a new body; the input is untouched (the walk writes through the
    /// shared TShape Arcs, so it runs on a deep clone).
    pub fn reverse_faces(&self) -> Result<Body> {
        self.reverse_faces_selected(&[])
    }

    /// Turn the selected face occurrences of a SURFACE body over: each
    /// picked face occurrence flips its orientation (an empty selection
    /// flips every face, the [`Self::reverse_faces`] contract). Ordinals
    /// follow the body's face occurrence order.
    pub fn reverse_faces_selected(&self, face_indices: &[usize]) -> Result<Body> {
        if self.nb_solids() > 0 {
            return Err(GeometryError::Invalid(
                "reverse_faces consumes surface bodies (open shells or lone faces); \
                 a solid's faces already face out"
                    .into(),
            ));
        }
        if self.face_count() == 0 {
            return Err(GeometryError::Invalid(
                "reverse_faces needs a body carrying at least one face".into(),
            ));
        }
        if self.is_occt_rust() {
            return reverse_faces_thrivima(self, face_indices);
        }
        #[cfg(feature = "kernel-solidcore")]
        if self.is_solidcore() {
            return self.solidcore_reverse_faces_selected(face_indices);
        }
        Err(GeometryError::BackendUnsupported(
            "reverse_faces: the body's backend is not supported".into(),
        ))
    }

    /// Take a body's faces apart (SolidCraft `surface.unstitch`): every face
    /// becomes its own one-face shell, and the shells are collected into a
    /// COMPOUND. Shared edges and vertices are duplicated per face, so the
    /// pieces are genuinely independent (a shared adopt would keep the shell
    /// sewn).
    ///
    /// Gates: the body must carry at least two faces. SolidCraft also answers
    /// the faces LEFT as a second body; rcad's feature tree has one result per
    /// feature, so the leftovers are folded into the same compound.
    ///
    /// The result is a new body; the input is untouched.
    pub fn unstitch(&self) -> Result<Body> {
        if self.face_count() < 2 {
            return Err(GeometryError::Invalid(
                "unstitch needs a body carrying at least two faces".into(),
            ));
        }
        if self.is_occt_rust() {
            return crate::thrivima_surface::unstitch(self);
        }
        Err(GeometryError::BackendUnsupported(
            "unstitch: the body's backend is not supported".into(),
        ))
    }

    /// Fill a closed profile with a planar FACE (SolidCraft `surface.patch`,
    /// its sketch arm): the profile's segments are chained into a wire and a
    /// face is built on the plane fitted from it
    /// (`BRepBuilderAPI_MakeFace(wire)`).
    ///
    /// Gates: the profile must carry at least one segment and CLOSE (the last
    /// segment's end meets the first's start) — a face needs a closed
    /// boundary.
    pub fn patch_profile(profile: &[ProfileSegment]) -> Result<Body> {
        crate::thrivima_surface::patch_profile(profile)
    }

    /// Fill MULTIPLE closed profiles with one planar face: the first profile
    /// is the outer loop, the rest are holes. The solidcore arm passes every
    /// profile's curves to `create_planar_faces` in one call (the kernel
    /// splits the loops into nested faces and drops the odd-nesting ones, so
    /// the inner loops become holes); the OCCT arm builds the outer face and
    /// attaches each inner loop as an extra wire on the same face.
    pub fn patch_profiles(profiles: &[Vec<ProfileSegment>]) -> Result<Body> {
        crate::thrivima_surface::patch_profiles(profiles)
    }

    /// Knit (sew) a set of SURFACE bodies into a single shell body.
    ///
    /// Gates: at least one input body; every input must be a surface body (no
    /// solids — sewing solids is a different operation) carrying at least one
    /// face; the tolerance must be finite and positive; the result must be
    /// exactly one shell carrying at least one face.
    ///
    /// The sewn shell keeps every input face's surface and boundary curves, so
    /// the shell is a usable B-rep: its faces are visible to `face_count` /
    /// `shell_bodies` and its `area()` integrates.
    pub fn knit(bodies: &[Body], tolerance: f64) -> Result<Body> {
        if bodies.is_empty() {
            return Err(GeometryError::Invalid("knit needs at least one body".into()));
        }
        if !tolerance.is_finite() || tolerance <= 0.0 {
            return Err(GeometryError::Invalid(
                "knit needs a finite positive tolerance".into(),
            ));
        }
        for (i, body) in bodies.iter().enumerate() {
            if body.nb_solids() > 0 {
                return Err(GeometryError::Invalid(format!(
                    "knit consumes surface bodies (open shells or lone faces); input {i} carries solids"
                )));
            }
            if body.face_count() == 0 {
                return Err(GeometryError::Invalid(format!(
                    "knit input {i} carries no faces"
                )));
            }
        }
        guard("knit", || crate::thrivima_surface::knit(bodies, tolerance))
    }

    /// Build a boundary patch face through 2 to 4 boundary curves (SolidCraft
    /// `surface.boundary`, the sketch-loop arm): the OCCT
    /// `GeomFill_BSplineCurves` filling of the curves, answered as a face
    /// bounded by the surface's own four boundary iso-curves.
    ///
    /// `segments` are the sketch's exact pieces (a line or an arc each), in
    /// loop order: the end of one is the start of the next, and the last ends
    /// where the first begins (the caller checks the chain — this function
    /// only refuses a count outside 2..=4 and a curve with no length).
    ///
    /// The filling follows SolidCraft's case split: TWO boundaries are the
    /// two sides of a bridge (the ruled `GeomFill_BSplineCurves` Stretch
    /// fill), THREE carry one side collapsed to the corner opposite the
    /// first curve (the Stretch fill over the degenerate fourth boundary),
    /// and FOUR are the Coons patch of the loop (`CoonsStyle`). The Coons
    /// fill needs at least four poles in each direction, so a boundary
    /// carrying fewer (a line has two) is degree-elevated to three first —
    /// an exact elevation, the same curve.
    ///
    /// The face carries four edges — the surface's boundary iso-curves — so
    /// its pcurves are the UV rectangle's edges and the face is a usable
    /// B-rep: the boundary edges can be stitched ([`Body::knit`]) and the
    /// face integrates.
    ///
    /// Honest boundary: SolidCraft's `surface.boundary` also takes a NETWORK
    /// of curves in two directions (a Gordon surface) and a per-side
    /// continuity order (G0..G3, needs a support surface); rcad's v1 exposes
    /// the sketch-loop arm only.
    pub fn boundary_patch(segments: &[ProfileSegment]) -> Result<Body> {
        crate::thrivima_surface::boundary_patch(segments)
    }

    /// Extend a PLANAR face's boundary edges outward in the face's own plane
    /// by `distance` (SolidCraft `surface.extend`'s exact planar path: the
    /// chosen straight edges move out along their in-plane outward normal,
    /// their neighbours lengthened to meet them — a mitred corner).
    ///
    /// `at` addresses the body's edge OCCURRENCE order (the document layer's
    /// convention). The result is a NEW body; the input is untouched.
    ///
    /// Gates: the distance must be finite and positive; at least one edge
    /// must be picked; the body must carry exactly ONE face; that face must
    /// be a PLANE with a single outer wire (no holes) whose edges are all
    /// straight; every pick must name one of them.
    ///
    /// Honest boundary: SolidCraft's `surface.extend` also continues curved
    /// surfaces (natural / tangent / curvature modes), extends up to a plane
    /// or another face (`up_to`), runs back to the surface's own bounds, and
    /// mitres a corner shared by two extended edges of DIFFERENT faces.
    /// rcad's v1 is the exact planar path only.
    /// The Thrivima `extend_planar_face` (the neutral planar path): a
    /// single planar face's picked straight boundary edges shift outward
    /// in-plane by `distance`, their neighbours mitred, and the polygon
    /// rebuilds as a fresh planar face.
    fn thrivima_extend_planar_face(&self, at: &[usize], distance: f64) -> Result<Body> {
        use crate::geom_value::{CurveValue, SurfaceValue};
        use crate::thrivima_bridge as tb;
        use glam::{DVec2, DVec3};

        let face_count = self.face_count();
        if face_count != 1 {
            return Err(GeometryError::Invalid(format!(
                "extend needs a body carrying exactly one face, this body carries {face_count}"
            )));
        }
        let occ = self
            .occurrences()
            .map_err(|e| GeometryError::Failed(format!("extend: {e}")))?;
        let roots = self.thrivima_roots();
        let Some(fo) = occ.faces.first().copied() else {
            return Err(GeometryError::Invalid(
                "extend needs a body carrying exactly one face, this body carries 0".into(),
            ));
        };
        let Some((face, world)) = tb::thrivima_nth_occurrence(&roots, fo.tshape_idx) else {
            return Err(GeometryError::Failed(
                "extend: the face occurrence does not resolve".into(),
            ));
        };
        let sv = tb::face_surface_value(&face).map(|v| v.placed(world));
        let (origin, normal, x_dir) = match sv {
            Some(SurfaceValue::Plane { origin, normal, x_dir }) => {
                (origin, normal.normalize_or_zero(), x_dir.normalize_or_zero())
            }
            _ => {
                return Err(GeometryError::Invalid(
                    "extend v1 continues a PLANAR face only".into(),
                ))
            }
        };
        let y_dir = normal.cross(x_dir).normalize_or_zero();
        // The single outer wire (a face with holes refuses).
        let wires: Vec<_> = tb::shape_children(&face)
            .into_iter()
            .filter(|w| w.shape_type() == occt_topo::ShapeEnum::Wire)
            .collect();
        if wires.len() != 1 {
            return Err(GeometryError::Invalid(
                "extend v1 does not extend a face with holes".into(),
            ));
        }
        let wire = &wires[0];
        let wire_world = tb::compose_world(&world, wire);
        // The wire edges in traversal order, each with its edge-occurrence
        // ordinal (needed for the pick match).
        let mut lines: Vec<(DVec3, DVec3, usize)> = Vec::new();
        for e in tb::shape_children(wire) {
            if e.shape_type() != occt_topo::ShapeEnum::Edge {
                continue;
            }
            let edge_world = tb::compose_world(&wire_world, &e);
            let Some((curve, range)) = tb::edge_curve_local(&e) else {
                return Err(GeometryError::Invalid(
                    "extend v1 extends a face whose edges are all straight".into(),
                ));
            };
            let CurveValue::Line { origin: o, direction: d } = curve else {
                return Err(GeometryError::Invalid(
                    "extend v1 extends a face whose edges are all straight".into(),
                ));
            };
            let a = edge_world.transform_point3(o + d * range[0]);
            let b = edge_world.transform_point3(o + d * range[1]);
            let ordinal = occ.edges.iter().position(|eo| {
                tb::thrivima_nth_occurrence(&roots, eo.tshape_idx).is_some_and(|(es, ew)| {
                    es.tshape_addr() == e.tshape_addr()
                        && (ew.translation - edge_world.translation).length_squared() < 1e-18
                })
            });
            let Some(ordinal) = ordinal else { continue };
            lines.push((a, b, ordinal));
        }
        let n = lines.len();
        if n < 3 {
            return Err(GeometryError::Invalid(
                "extend needs a face boundary of at least three edges".into(),
            ));
        }
        // The polygon orientation in the plane's own frame decides the
        // outward side (CCW leaves the interior on the left).
        let uv_of = |p: DVec3| {
            let r = p - origin;
            DVec2::new(r.dot(x_dir), r.dot(y_dir))
        };
        let mut area2 = 0.0f64;
        for i in 0..n {
            let (u0, v0) = uv_of(lines[i].0).into();
            let (u1, v1) = uv_of(lines[(i + 1) % n].0).into();
            area2 += u0 * v1 - u1 * v0;
        }
        let picked: std::collections::HashSet<usize> = at.iter().copied().collect();
        let mut matched = 0usize;
        let mut shifted: Vec<(DVec3, DVec3)> = Vec::with_capacity(n);
        for (a, b, ordinal) in lines.iter() {
            let direction = (*b - *a).normalize_or_zero();
            let outward = if area2 > 0.0 {
                direction.cross(normal)
            } else {
                normal.cross(direction)
            };
            let is_picked = picked.contains(ordinal);
            if is_picked {
                matched += 1;
            }
            let shift = if is_picked { distance } else { 0.0 };
            shifted.push((*a + outward * shift, direction));
        }
        if matched != picked.len() {
            return Err(GeometryError::Invalid(format!(
                "extend: {} of the {} picked edges are not boundary edges of the face",
                picked.len() - matched,
                picked.len()
            )));
        }
        let meet = |(p, d): (DVec3, DVec3), (q, e): (DVec3, DVec3)| -> Option<DVec3> {
            let w = q - p;
            let c = d.cross(e);
            let cc = c.dot(c);
            if cc < 1e-24 {
                return None;
            }
            Some(p + d * (w.cross(e).dot(c) / cc))
        };
        let mut corners = Vec::with_capacity(n);
        for i in 0..n {
            let prev = shifted[(i + n - 1) % n];
            let cur = shifted[i];
            corners.push(meet(prev, cur).unwrap_or(cur.0));
        }
        for i in 0..n {
            let j = (i + 1) % n;
            if (corners[j] - corners[i]).length() < 1e-9 {
                return Err(GeometryError::Invalid(
                    "extend collapsed an edge to a point".into(),
                ));
            }
        }
        let wire = tb::polygon_wire(&corners, true)
            .map_err(|e| GeometryError::Failed(format!("extend: {e}")))?;
        let face = crate::occt_payload::thrivima_face_from_wire(&wire)
            .map_err(|e| GeometryError::Failed(format!("extend: {e}")))?;
        Ok(crate::occt_payload::body_from_thrivima(vec![occt_topo::Shape::from(face)]))
    }

    pub fn extend_planar_face(&self, at: &[usize], distance: f64) -> Result<Body> {
        if !distance.is_finite() || distance <= 0.0 {
            return Err(GeometryError::Invalid(
                "extend needs a finite positive distance".into(),
            ));
        }
        if at.is_empty() {
            return Err(GeometryError::Invalid(
                "extend picks at least one boundary edge".into(),
            ));
        }
        self.thrivima_extend_planar_face(at, distance)
    }

    /// Untrim a surface body's holes (SolidCraft `surface.untrim`, its `holes`
    /// arm): the named inner loops are taken away, so each face covers the
    /// region its outer boundary encloses.
    ///
    /// `at` addresses the body's inner-loop OCCURRENCE order (face order, then
    /// inner-wire order — the document layer's convention); an empty slice
    /// removes every hole. The result is a NEW body; the input is untouched
    /// (the walk writes through the shared TShape Arcs, so it runs on a deep
    /// clone).
    ///
    /// Honest boundary: SolidCraft's `untrim` can also restore a face's OUTER
    /// boundary to its surface's natural bounds (`outer`), pick holes by 3D
    /// points, and untrim a surface body's face in place; rcad's v1 removes
    /// holes only, and a body carrying no holes is refused.
    pub fn untrim_holes(&self, at: &[usize]) -> Result<Body> {
        if self.is_occt_rust() {
            return crate::thrivima_surface::untrim_holes(self, at);
        }
        Err(GeometryError::BackendUnsupported(
            "untrim_holes: the body's backend is not supported".into(),
        ))
    }

    /// Build a ruled strip off ONE of a body's edges (SolidCraft
    /// `surface.ruled`, its single-edge arm): the ruled surface between the
    /// edge and its own translation along `direction` by `distance`.
    ///
    /// `edge` addresses the body's edge OCCURRENCE order (the document layer's
    /// convention). The result is a NEW surface body whose boundary carries
    /// the edge itself, so the strip stands on the body's own edge (the two
    /// are stitched by geometry, not merged).
    ///
    /// Gates: the distance must be finite and positive; the direction must
    /// have a length; the edge must carry a line or a circle.
    ///
    /// Honest boundary: SolidCraft's `surface.ruled` takes a CHAIN of edges
    /// (the strips share side edges and mitre at corners), derives the ruling
    /// from the face beside the edge (normal / tangent / draft angle) or a
    /// fixed vector, and fits a ruled B-spline for a curved edge whose
    /// rulings are not affine. rcad's v1 is one straight or circular edge
    /// with a fixed direction, which `GeomFill_BSplineCurves` answers exactly.
    pub fn ruled_strip(
        &self,
        edge: usize,
        direction: glam::DVec3,
        distance: f64,
    ) -> Result<Body> {
        if !distance.is_finite() || distance <= 0.0 || distance >= 1e6 {
            return Err(GeometryError::Invalid(
                "ruled_strip needs a finite positive distance".into(),
            ));
        }
        let direction = direction.normalize();
        if !direction.is_finite() {
            return Err(GeometryError::Invalid(
                "ruled_strip needs a direction with a length".into(),
            ));
        }
        if self.is_occt_rust() {
            return crate::thrivima_surface::ruled_strip(self, edge, direction, distance);
        }
        #[cfg(feature = "kernel-solidcore")]
        if self.is_solidcore() {
            return self.solidcore_ruled_strip(edge, direction, distance);
        }
        Err(GeometryError::BackendUnsupported(
            "ruled_strip: the body's backend is not supported".into(),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DVec3;

    fn plate() -> Body {
        Body::planar_rect(
            DVec3::ZERO,
            DVec3::X,
            DVec3::Y,
            0.0,
            10.0,
            0.0,
            10.0,
        )
        .expect("plate")
    }

    fn loop_segments(corners: &[DVec3]) -> Vec<ProfileSegment> {
        let n = corners.len();
        (0..n)
            .map(|i| ProfileSegment::Line {
                p0: corners[i],
                p1: corners[(i + 1) % n],
            })
            .collect()
    }

    /// A 20x20 planar face with a 10x10 hole at (5..15)^2 (area 300).
    fn holed_plate() -> Body {
        let outer = [
            DVec3::ZERO,
            DVec3::new(20.0, 0.0, 0.0),
            DVec3::new(20.0, 20.0, 0.0),
            DVec3::new(0.0, 20.0, 0.0),
        ];
        let hole = [
            DVec3::new(5.0, 5.0, 0.0),
            DVec3::new(15.0, 5.0, 0.0),
            DVec3::new(15.0, 15.0, 0.0),
            DVec3::new(5.0, 15.0, 0.0),
        ];
        Body::patch_profiles(&[loop_segments(&outer), loop_segments(&hole)])
            .expect("the holed plate builds")
    }

    /// A 10x10 plate face thickened by 2 answers the exact 200-volume prism,
    /// one solid, on either side (the sign picks the normal direction).
    #[test]
    fn plate_face_thickens_to_the_exact_prism() {
        let plate = plate();
        assert_eq!(plate.nb_solids(), 0, "a planar face is a surface body");
        assert!(plate.nb_shells() >= 1 || plate.face_count() >= 1, "the face is addressable");

        let out = plate.thicken(2.0).expect("thicken builds");
        assert_eq!(out.nb_solids(), 1, "one solid");
        let v = out.volume();
        assert!((v - 200.0).abs() < 1e-6, "volume {v} != 200");

        // The negative side is sign-legal in OCCT (BRepOffsetAPI_MakeThickSolid
        // offsets against the shell normal): the same 200-volume prism, built
        // on the -Z side.  The former "zero-measure solid" pin recorded an
        // rcad measurement defect (the pool scan found no root for the
        // negative-side result), not an OCCT behaviour; reversed to the OCCT
        // truth (检查项 13).
        let neg = plate.thicken(-2.0).expect("the negative side builds");
        assert_eq!(neg.nb_solids(), 1, "one solid on the negative side");
        assert!((neg.volume() - 200.0).abs() < 1e-6, "negative volume");
        let [lo, hi] = neg.bounding_box().expect("negative bbox");
        assert!((lo.z + 2.0).abs() < 1e-6 && hi.z.abs() < 1e-6, "the prism sits on -Z");
    }

    /// Symmetric thicken spans half the thickness on each side of the
    /// plate: thickness 2 answers a 200-volume prism at z -1..+1.
    #[test]
    fn plate_face_thickens_symmetrically_about_the_sheet() {
        let plate = plate();
        let out = plate.thicken_symmetric(2.0).expect("symmetric thicken builds");
        assert_eq!(out.nb_solids(), 1, "one solid");
        let v = out.volume();
        assert!((v - 200.0).abs() < 1e-6, "volume {v} != 200");
        let [lo, hi] = out.bounding_box().expect("bbox");
        assert!(
            (lo.z + 1.0).abs() < 1e-6 && (hi.z - 1.0).abs() < 1e-6,
            "symmetric prism z {lo:?}..{hi:?} vs -1..+1"
        );
        assert!(matches!(
            plate.thicken_symmetric(0.0),
            Err(GeometryError::Invalid(_))
        ));
        assert!(matches!(
            plate.thicken_symmetric(-2.0),
            Err(GeometryError::Invalid(_))
        ));
    }

    /// The gates: thicken refuses solids (hollow's job), zero thickness and
    /// non-finite thickness.
    #[test]
    fn gates() {
        let solid = Body::box_solid(10.0, 10.0, 10.0).unwrap();
        assert!(matches!(solid.thicken(1.0), Err(GeometryError::Invalid(_))));

        let plate = plate();
        assert!(matches!(plate.thicken(0.0), Err(GeometryError::Invalid(_))));
        assert!(matches!(
            plate.thicken(f64::NAN),
            Err(GeometryError::Invalid(_))
        ));
    }

    /// Two coplanar 10x10 faces sharing an edge knit into one open shell: two
    /// faces, no solids, and the exact 200 area.
    #[test]
    fn knit_two_coplanar_faces_into_one_shell() {
        let f1 = plate();
        let f2 = Body::planar_rect(
            DVec3::new(10.0, 0.0, 0.0),
            DVec3::X,
            DVec3::Y,
            0.0,
            10.0,
            0.0,
            10.0,
        )
        .expect("second plate");

        let out = Body::knit(&[f1, f2], 1e-6).expect("knit builds");
        assert_eq!(out.nb_solids(), 0, "a shell body carries no solids");
        assert_eq!(out.nb_shells(), 1, "one shell");
        assert_eq!(out.face_count(), 2, "both faces");
        assert_eq!(out.shell_bodies().len(), 1, "the shell is addressable");
        assert_eq!(out.face_bodies().len(), 2, "both faces are addressable");
        let a = out.area();
        assert!((a - 200.0).abs() < 1e-6, "area {a} != 200");
    }

    /// A single face knits to itself: the canonical sewing has no free-edge
    /// partner to join, so the SewedShape is the bare face (no forced
    /// shell wrap — the former assembler invention, checklist 13).
    #[test]
    fn knit_single_face_stays_a_face() {
        let out = Body::knit(&[plate()], 1e-6).expect("knit builds");
        assert_eq!(out.nb_solids(), 0);
        assert_eq!(out.nb_shells(), 0);
        assert_eq!(out.face_count(), 1);
        let a = out.area();
        assert!((a - 100.0).abs() < 1e-6, "area {a} != 100");
    }

    /// `reverse_faces` re-aims a surface body's normals: a CLOSED shell's
    /// signed volume changes sign (the integrator composes the face
    /// occurrence orientation), and the input body is untouched.
    #[test]
    fn reverse_faces_flips_the_signed_volume() {
        // A 5x2 rectangle (x 5..10, y 3..5) revolved about X: a closed shell
        // (outer + inner cylinder, two annuli) whose enclosed volume is the
        // material between r=3 and r=5 over length 5 = 80*pi.
        let profile = [
            DVec3::new(5.0, 3.0, 0.0),
            DVec3::new(10.0, 3.0, 0.0),
            DVec3::new(10.0, 5.0, 0.0),
            DVec3::new(5.0, 5.0, 0.0),
        ];
        let shell = Body::revolve_profile_surface(
            &profile,
            DVec3::ZERO,
            DVec3::X,
            std::f64::consts::TAU,
        )
        .expect("revolve");
        assert_eq!(shell.nb_solids(), 0, "a shell body");
        assert_eq!(shell.face_count(), 4, "four lateral faces");
        let before = shell.volume();
        assert!(
            (before.abs() - 80.0 * std::f64::consts::PI).abs() < 1e-6,
            "the closed shell encloses 80*pi, got {before}"
        );

        let turned = shell.reverse_faces().expect("reverse faces");
        assert_eq!(turned.face_count(), 4, "the same faces");
        assert_eq!(turned.nb_solids(), 0, "still a surface body");
        let after = turned.volume();
        assert!(
            (after + before).abs() < 1e-6,
            "the signed volume flips: {before} -> {after}"
        );
        // The walk runs on a deep clone: the input body is untouched.
        assert!(
            (shell.volume() - before).abs() < 1e-12,
            "the input body was mutated"
        );
    }

    /// `reverse_faces_selected` flips only the picked face occurrence on
    /// both backends; the empty selection matches `reverse_faces`.
    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn reverse_faces_selected_flips_only_the_picked_face_on_both_backends() {
        let rect = |p0: DVec3, p1: DVec3| ProfileSegment::Line { p0, p1 };
        let segments = [
            rect(DVec3::new(5.0, 3.0, 0.0), DVec3::new(10.0, 3.0, 0.0)),
            rect(DVec3::new(10.0, 3.0, 0.0), DVec3::new(10.0, 5.0, 0.0)),
            rect(DVec3::new(10.0, 5.0, 0.0), DVec3::new(5.0, 5.0, 0.0)),
            rect(DVec3::new(5.0, 5.0, 0.0), DVec3::new(5.0, 3.0, 0.0)),
        ];
        let profile = [
            DVec3::new(5.0, 3.0, 0.0),
            DVec3::new(10.0, 3.0, 0.0),
            DVec3::new(10.0, 5.0, 0.0),
            DVec3::new(5.0, 5.0, 0.0),
        ];
        let tau = std::f64::consts::TAU;
        let occt_shell = Body::revolve_profile_surface(&profile, DVec3::ZERO, DVec3::X, tau)
            .expect("OCCT shell");
        let sc_shell = Body::solidcore_extrude_walls(&segments, DVec3::Z, 5.0)
            .expect("solidcore shell");
        for shell in [occt_shell, sc_shell] {
            let backend = if shell.is_solidcore() { "solidcore" } else { "occt" };
            assert_eq!(shell.nb_solids(), 0, "{backend}: surface body");
            assert_eq!(shell.face_count(), 4, "{backend}: four faces");
            let reverse = |indices: &[usize]| {
                if shell.is_solidcore() {
                    shell.solidcore_reverse_faces_selected(indices)
                } else {
                    shell.reverse_faces_selected(indices)
                }
            };
            let all = reverse(&[]).expect("reverse all");
            assert_eq!(all.face_count(), 4, "{backend}: all faces stay");
            assert!(
                reverse(&[99]).is_err(),
                "{backend}: out-of-range face refused"
            );
            if shell.is_solidcore() {
                let upward = |b: &Body| -> Vec<solidcore::topology::FaceuseId> {
                    let brep = crate::repr::lock_solidcore(b);
                    let faces = solidcore::query::api_queries::get_faces(&brep).expect("faces");
                    faces
                        .into_iter()
                        .map(|f| {
                            solidcore::topology::face::p2::upward_faceuse(&brep, f)
                                .expect("upward")
                                .expect("faceuse")
                        })
                        .collect()
                };
                let before = upward(&shell);
                let after_all = upward(&all);
                let after_empty = upward(&reverse(&[]).expect("empty"));
                for i in 0..4 {
                    assert_ne!(
                        after_all[i], before[i],
                        "solidcore: reverse all flips face {i}"
                    );
                    assert_eq!(
                        after_empty[i], after_all[i],
                        "solidcore: empty selection matches reverse all"
                    );
                }
                let one = reverse(&[2]).expect("reverse one");
                let after_one = upward(&one);
                for i in 0..4 {
                    if i == 2 {
                        assert_ne!(
                            after_one[i], before[i],
                            "solidcore: selected face 2 flips"
                        );
                    } else {
                        assert_eq!(
                            after_one[i], before[i],
                            "solidcore: unselected face {i} stays"
                        );
                    }
                }
            } else {
                let before = shell.volume();
                let after = all.volume();
                assert!(
                    (after + before).abs() < 1e-5,
                    "{backend}: empty selection flips all: {after} vs {before}"
                );
                let lone: Vec<f64> = shell.face_bodies().iter().map(|f| f.volume()).collect();
                let k = lone
                    .iter()
                    .enumerate()
                    .max_by(|a, b| a.1.abs().partial_cmp(&b.1.abs()).unwrap())
                    .map(|(i, _)| i)
                    .expect("four faces");
                assert!(
                    lone[k].abs() > 1e-6,
                    "{backend}: a face carries signed flux ({lone:?})"
                );
                let one = reverse(&[k]).expect("reverse one");
                let flux_after: Vec<f64> =
                    one.face_bodies().iter().map(|f| f.volume()).collect();
                for i in 0..4 {
                    let want = if i == k { -lone[i] } else { lone[i] };
                    assert!(
                        (flux_after[i] - want).abs() < 1e-6,
                        "{backend}: face {i} flux {} vs {want} (picked {k})",
                        flux_after[i]
                    );
                }
            }
        }
    }

    /// `unstitch` takes a shell apart: every face becomes its own one-face
    /// shell inside a compound, the face count and area are unchanged, and the
    /// input shell stays sewn.
    #[test]
    fn unstitch_takes_a_shell_apart() {
        let f1 = plate();
        let f2 = Body::planar_rect(
            DVec3::new(10.0, 0.0, 0.0),
            DVec3::X,
            DVec3::Y,
            0.0,
            10.0,
            0.0,
            10.0,
        )
        .expect("second plate");
        let sewn = Body::knit(&[f1, f2], 1e-6).expect("knit");
        assert_eq!(sewn.face_count(), 2, "two faces");
        assert_eq!(sewn.nb_shells(), 1, "one sewn shell");

        let apart = sewn.unstitch().expect("unstitch");
        assert_eq!(apart.nb_solids(), 0, "surface bodies");
        assert_eq!(apart.nb_shells(), 2, "one shell per face");
        assert_eq!(apart.face_count(), 2, "the same faces");
        let a = apart.area();
        assert!((a - 200.0).abs() < 1e-6, "area {a} != 200");
        // The walk builds a NEW pool: the input shell stays sewn.
        assert_eq!(sewn.nb_shells(), 1, "the input was mutated");
    }

    /// `patch_profile` fills a closed profile with ONE planar face: a
    /// 10x10 rectangle answers exactly the 100 area.
    #[test]
    fn patch_profile_fills_a_rectangle() {
        let segments = [
            ProfileSegment::Line {
                p0: DVec3::ZERO,
                p1: DVec3::new(10.0, 0.0, 0.0),
            },
            ProfileSegment::Line {
                p0: DVec3::new(10.0, 0.0, 0.0),
                p1: DVec3::new(10.0, 10.0, 0.0),
            },
            ProfileSegment::Line {
                p0: DVec3::new(10.0, 10.0, 0.0),
                p1: DVec3::new(0.0, 10.0, 0.0),
            },
            ProfileSegment::Line {
                p0: DVec3::new(0.0, 10.0, 0.0),
                p1: DVec3::ZERO,
            },
        ];
        let face = Body::patch_profile(&segments).expect("patch builds");
        assert_eq!(face.nb_solids(), 0, "a lone face is a surface body");
        assert_eq!(face.face_count(), 1, "one face");
        let a = face.area();
        assert!((a - 100.0).abs() < 1e-9, "area {a} != 100");
    }

    /// A full circle profile (ONE closed edge, one vertex) still patches: the
    /// plane comes from the edge's own frame.
    #[test]
    fn patch_profile_fills_a_circle() {
        let tau = std::f64::consts::TAU;
        let segments = [ProfileSegment::Arc {
            p0: DVec3::new(5.0, 0.0, 0.0),
            p1: DVec3::new(5.0, 0.0, 0.0),
            center: DVec3::ZERO,
            normal: DVec3::Z,
            x_dir: DVec3::X,
            y_dir: DVec3::Y,
            radius: 5.0,
            t0: 0.0,
            t1: tau,
        }];
        let face = Body::patch_profile(&segments).expect("patch builds");
        assert_eq!(face.face_count(), 1, "one face");
        let a = face.area();
        assert!(
            (a - 25.0 * std::f64::consts::PI).abs() < 1e-9,
            "area {a} != 25*pi"
        );
    }

    /// `boundary_patch` through the four sides of a 10x10 square answers a
    /// flat Coons patch of area exactly 100, carrying four boundary edges.
    #[test]
    fn boundary_patch_fills_a_square_loop() {
        let segments = [
            ProfileSegment::Line {
                p0: DVec3::ZERO,
                p1: DVec3::new(10.0, 0.0, 0.0),
            },
            ProfileSegment::Line {
                p0: DVec3::new(10.0, 0.0, 0.0),
                p1: DVec3::new(10.0, 10.0, 0.0),
            },
            ProfileSegment::Line {
                p0: DVec3::new(10.0, 10.0, 0.0),
                p1: DVec3::new(0.0, 10.0, 0.0),
            },
            ProfileSegment::Line {
                p0: DVec3::new(0.0, 10.0, 0.0),
                p1: DVec3::ZERO,
            },
        ];
        let out = Body::boundary_patch(&segments).expect("patch builds");
        assert_eq!(out.face_count(), 1, "one face");
        assert_eq!(out.edge_count(), 4, "four boundary edges");
        assert!(
            (out.area() - 100.0).abs() < 1e-6,
            "a flat Coons patch of a 10x10 square has area {} != 100",
            out.area()
        );
    }

    /// `boundary_patch` through TWO boundaries is the bridge: two parallel
    /// 10-long lines 10 apart answer a ruled patch of area exactly 100.
    #[test]
    fn boundary_patch_joins_two_boundaries() {
        let segments = [
            ProfileSegment::Line {
                p0: DVec3::ZERO,
                p1: DVec3::new(10.0, 0.0, 0.0),
            },
            ProfileSegment::Line {
                p0: DVec3::new(0.0, 10.0, 0.0),
                p1: DVec3::new(10.0, 10.0, 0.0),
            },
        ];
        let out = Body::boundary_patch(&segments).expect("patch builds");
        assert_eq!(out.face_count(), 1, "one face");
        assert_eq!(out.edge_count(), 4, "both boundaries plus the two end caps");
        assert!(
            (out.area() - 100.0).abs() < 1e-6,
            "a ruled patch between the lines has area {} != 100",
            out.area()
        );
    }

    /// `extend_planar_face` pushes a planar face's chosen boundary edges out
    /// in the face's own plane by the distance, mitring the corners: a 10x10
    /// plate extended on all four sides by 2 is a 14x14 plate (area 196).
    #[test]
    fn extend_planar_face_mitres_the_corners() {
        let plate = plate();
        assert!(
            (plate.area() - 100.0).abs() < 1e-9,
            "input area {}",
            plate.area()
        );
        let out = plate
            .extend_planar_face(&[0, 1, 2, 3], 2.0)
            .expect("extend builds");
        assert_eq!(out.face_count(), 1, "one face");
        assert_eq!(out.edge_count(), 4, "four edges");
        assert!(
            (out.area() - 196.0).abs() < 1e-6,
            "a 10x10 plate extended by 2 on every side has area {} != 196",
            out.area()
        );
        // The exchange runs on a fresh pool: the input is untouched.
        assert!((plate.area() - 100.0).abs() < 1e-9, "input mutated");
    }

    /// `untrim_holes` takes a face's inner loops away: a 20x20 plate with a
    /// 10x10 hole (area 300) becomes the full 400 plate, and naming one hole
    /// removes exactly that one.
    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn untrim_holes_fills_the_inner_loops() {
        let body = holed_plate();
        assert_eq!(body.face_count(), 1, "one face");
        assert!(
            (body.area() - 300.0).abs() < 1e-9,
            "a 20x20 plate with a 10x10 hole has area {} != 300",
            body.area()
        );

        let out = body.untrim_holes(&[]).expect("untrim builds");
        assert_eq!(out.face_count(), 1, "still one face");
        assert!(
            (out.area() - 400.0).abs() < 1e-9,
            "untrimmed, the face covers the whole plate: area {} != 400",
            out.area()
        );
        // The input is untouched.
        assert!((body.area() - 300.0).abs() < 1e-9, "input mutated");
    }

    /// `ruled_strip` builds a flange off one edge: a 10-long straight edge
    /// pushed 2 along the face normal answers a 10x2 rectangle (area 20),
    /// standing on the edge.
    #[test]
    fn ruled_strip_builds_a_flange_off_an_edge() {
        let plate = plate();
        let out = plate.ruled_strip(0, DVec3::Z, 2.0).expect("ruled builds");
        assert_eq!(out.face_count(), 1, "one strip face");
        assert_eq!(
            out.edge_count(),
            4,
            "the edge plus its copy plus the two end caps"
        );
        assert!(
            (out.area() - 20.0).abs() < 1e-6,
            "a 10-long edge ruled 2 out has area {} != 20",
            out.area()
        );
        // The source is untouched.
        assert!((plate.area() - 100.0).abs() < 1e-9, "input mutated");
    }

    /// The gates: a non-positive distance, a direction with no length, and an
    /// edge ordinal that does not exist.
    #[test]
    fn ruled_strip_gates() {
        let plate = plate();
        assert!(matches!(
            plate.ruled_strip(0, DVec3::Z, 0.0),
            Err(GeometryError::Invalid(_))
        ));
        assert!(matches!(
            plate.ruled_strip(0, DVec3::ZERO, 2.0),
            Err(GeometryError::Invalid(_))
        ));
        assert!(matches!(
            plate.ruled_strip(usize::MAX, DVec3::Z, 2.0),
            Err(GeometryError::Invalid(_))
        ));
    }

    /// The gates: a body with no holes, and a hole ordinal that does not exist.
    #[test]
    fn untrim_holes_gates() {
        let plate = plate();
        assert!(matches!(
            plate.untrim_holes(&[]),
            Err(GeometryError::Invalid(_))
        ));
        let body = holed_plate();
        assert!(matches!(
            body.untrim_holes(&[usize::MAX]),
            Err(GeometryError::Invalid(_))
        ));
    }

    /// The gates: a non-positive distance, an empty pick, a non-planar face,
    /// and a pick that is not one of the face's boundary edges.
    #[test]
    fn extend_planar_face_gates() {
        let plate = plate();
        assert!(matches!(
            plate.extend_planar_face(&[0], 0.0),
            Err(GeometryError::Invalid(_))
        ));
        assert!(matches!(
            plate.extend_planar_face(&[], 2.0),
            Err(GeometryError::Invalid(_))
        ));
        assert!(matches!(
            plate.extend_planar_face(&[usize::MAX], 2.0),
            Err(GeometryError::Invalid(_))
        ));
        // A cylinder's lateral face is a single non-planar face.
        let cyl = Body::cylinder(DVec3::ZERO, DVec3::Z, DVec3::X, 5.0, 10.0).expect("cylinder");
        assert!(matches!(
            cyl.extend_planar_face(&[0], 2.0),
            Err(GeometryError::Invalid(_))
        ));
    }

    /// The gates: a patch joins 2 to 4 boundaries.
    #[test]
    fn boundary_patch_gates() {
        let one = [ProfileSegment::Line {
            p0: DVec3::ZERO,
            p1: DVec3::X,
        }];
        assert!(matches!(
            Body::boundary_patch(&one),
            Err(GeometryError::Invalid(_))
        ));
        let five = [
            ProfileSegment::Line {
                p0: DVec3::ZERO,
                p1: DVec3::X,
            },
            ProfileSegment::Line {
                p0: DVec3::ZERO,
                p1: DVec3::X,
            },
            ProfileSegment::Line {
                p0: DVec3::ZERO,
                p1: DVec3::X,
            },
            ProfileSegment::Line {
                p0: DVec3::ZERO,
                p1: DVec3::X,
            },
            ProfileSegment::Line {
                p0: DVec3::ZERO,
                p1: DVec3::X,
            },
        ];
        assert!(matches!(
            Body::boundary_patch(&five),
            Err(GeometryError::Invalid(_))
        ));
    }

    /// The gates: patch refuses an empty profile and an open one.
    #[test]
    fn patch_profile_gates() {
        assert!(matches!(
            Body::patch_profile(&[]),
            Err(GeometryError::Invalid(_))
        ));
        let open = [ProfileSegment::Line {
            p0: DVec3::ZERO,
            p1: DVec3::new(10.0, 0.0, 0.0),
        }];
        assert!(matches!(
            Body::patch_profile(&open),
            Err(GeometryError::Invalid(_))
        ));
    }

    /// `offset_faces` offsets a SUBSET and answers a body carrying ONLY those
    /// faces (SolidCraft's picked-face semantics): one face of a box offset by
    /// 2 is a single congruent 10x10 plane, and the source is untouched.
    #[test]
    fn offset_faces_offsets_only_the_picked_faces() {
        let b = Body::box_solid(10.0, 10.0, 10.0).expect("box");
        let out = b.offset_faces(&[0], 2.0).expect("offset builds");
        assert_eq!(out.face_count(), 1, "only the picked face rides along");
        assert_eq!(out.nb_solids(), 0, "a shell body");
        assert!(
            (out.area() - 100.0).abs() < 1e-9,
            "a 10x10 plane offset is congruent, area {}",
            out.area()
        );
        // The source body is untouched.
        assert_eq!(b.face_count(), 6, "the source kept its faces");
        assert!((b.volume() - 1000.0).abs() < 1e-9, "the source was mutated");
    }

    /// The gates: a slot that is not a face, and a zero distance, are refused.
    #[test]
    fn offset_faces_gates() {
        let b = Body::box_solid(10.0, 10.0, 10.0).expect("box");
        assert!(matches!(
            b.offset_faces(&[usize::MAX], 2.0),
            Err(GeometryError::Invalid(_))
        ));
        assert!(matches!(
            b.offset_faces(&[], 0.0),
            Err(GeometryError::Invalid(_))
        ));
    }

    /// The gates: unstitch refuses a body with fewer than two faces.
    #[test]
    fn unstitch_gates() {
        assert!(matches!(
            plate().unstitch(),
            Err(GeometryError::Invalid(_))
        ));
    }

    /// The gates: reverse_faces refuses a solid (its faces already face out).
    #[test]
    fn reverse_faces_gates() {
        let solid = Body::box_solid(10.0, 10.0, 10.0).unwrap();
        assert!(matches!(
            solid.reverse_faces(),
            Err(GeometryError::Invalid(_))
        ));
        assert!(plate().reverse_faces().is_ok(), "a lone face turns over");
    }

    /// A 10x10 planar face offset by 3 (and by -3) is congruent: the area is
    /// exactly 100.  The pure payload exchange (the face surface becomes
    /// Offset, the boundary pcurves stay on the basis) must still integrate.
    #[test]
    fn offset_plane_face_is_congruent() {
        let plate = plate();
        let before = plate.area();
        assert!((before - 100.0).abs() < 1e-9, "input area {before}");

        for d in [3.0, -3.0] {
            let out = plate.offset_surface(d).expect("offset builds");
            assert_eq!(out.face_count(), 1, "one face");
            let a = out.area();
            assert!((a - 100.0).abs() < 1e-9, "offset {d} area {a} != 100");
        }
        // The exchange runs on a deep clone: the input body is untouched.
        assert!((plate.area() - 100.0).abs() < 1e-9, "input mutated");
    }

    /// A 10x10x10 box offset by 1: every face is a plane, so the offset is
    /// congruent and the total area stays exactly 600.
    #[test]
    fn offset_box_is_congruent() {
        let boxl = Body::box_solid(10.0, 10.0, 10.0).expect("box");
        let before = boxl.area();
        assert!((before - 600.0).abs() < 1e-9, "input area {before}");

        let out = boxl.offset_surface(1.0).expect("offset builds");
        assert_eq!(out.face_count(), 6, "six faces");
        let a = out.area();
        assert!((a - 600.0).abs() < 1e-9, "offset area {a} != 600");
        assert!((boxl.area() - 600.0).abs() < 1e-9, "input mutated");
    }

    /// A cylinder r=5 h=10 offset by 2: the lateral face radius becomes 7
    /// (area 2*pi*7*10 = 140*pi) and the two planar caps are congruent
    /// (area 2*pi*5^2 = 50*pi), so the total is exactly 190*pi.
    #[test]
    fn offset_cylinder_scales_the_lateral_area() {
        let cyl = Body::cylinder(DVec3::ZERO, DVec3::Z, DVec3::X, 5.0, 10.0).expect("cylinder");
        let before = cyl.area();
        let expected_before = 2.0 * std::f64::consts::PI * 5.0 * 10.0
            + 2.0 * std::f64::consts::PI * 5.0 * 5.0;
        assert!(
            (before - expected_before).abs() < 1e-9,
            "input area {before} != {expected_before}"
        );

        let out = cyl.offset_surface(2.0).expect("offset builds");
        let a = out.area();
        let expected = 2.0 * std::f64::consts::PI * 7.0 * 10.0
            + 2.0 * std::f64::consts::PI * 5.0 * 5.0;
        assert!(
            (a - expected).abs() < 1e-9,
            "offset area {a} != {expected} (190*pi)"
        );
        assert!((cyl.area() - expected_before).abs() < 1e-9, "input mutated");

        // A negative offset shrinks the lateral radius to 3: 60*pi + 50*pi.
        let out = cyl.offset_surface(-2.0).expect("offset builds");
        let a = out.area();
        let expected = 2.0 * std::f64::consts::PI * 3.0 * 10.0
            + 2.0 * std::f64::consts::PI * 5.0 * 5.0;
        assert!(
            (a - expected).abs() < 1e-9,
            "negative offset area {a} != {expected} (110*pi)"
        );
    }

    /// A boolean union result (two overlapping boxes, all planar faces)
    /// offset by 1: the exchange works on bop-built faces too, and the area
    /// stays exactly 800 (the union is a 15x10x10 box).
    #[test]
    fn offset_boolean_result_is_congruent() {
        let a = Body::box_solid(10.0, 10.0, 10.0).expect("a");
        let b = Body::box_solid(10.0, 10.0, 10.0).expect("b");
        b.apply_transform(glam::DAffine3::from_translation(glam::DVec3::new(5.0, 0.0, 0.0)));
        let u = a.boolean(&b, crate::BoolOp::Union).expect("union");
        let before = u.area();
        assert!((before - 800.0).abs() < 1e-9, "input area {before}");

        let out = u.offset_surface(1.0).expect("offset builds");
        let after = out.area();
        assert!((after - 800.0).abs() < 1e-9, "offset area {after} != 800");
    }

    /// The offset runs along the face's OUTWARD normal.  `MakeBox`'s faces
    /// carry REVERSED occurrences (the stored surface normal is the raw axis
    /// direction, so a REVERSED occurrence looks at the back of it); an
    /// exchange that ignored the occurrence orientation would slide every
    /// face along the raw normal instead — the x=0 face would go to +x, the
    /// solid would translate, and the volume would not change at all.
    ///
    /// The pins are the divergence integral over the six moved 10x10 patches
    /// (they keep their UV domain, so they cover the central 10x10 of each
    /// face of the offset box): outward by 2 puts them at -2 and 12, reading
    /// 1400; inward by 2 puts them at 2 and 8, reading 600.  The centroid
    /// stays at the box centre either way.  The pre-fix exchange answered
    /// 1000 and a translated centroid for both signs.
    #[test]
    fn offset_runs_along_the_outward_normal() {
        let b = Body::box_solid(10.0, 10.0, 10.0).expect("box");
        let centre = DVec3::new(5.0, 5.0, 5.0);
        assert!((b.volume() - 1000.0).abs() < 1e-9, "box volume {}", b.volume());
        assert!(
            (b.centroid() - centre).length() < 1e-9,
            "box centroid {}",
            b.centroid()
        );

        let out = b.offset_surface(2.0).expect("offset builds");
        assert!(
            (out.volume() - 1400.0).abs() < 1e-6,
            "outward offset volume {} != 1400",
            out.volume()
        );
        assert!(
            (out.centroid() - centre).length() < 1e-9,
            "outward offset centroid {}",
            out.centroid()
        );

        let inw = b.offset_surface(-2.0).expect("offset builds");
        assert!(
            (inw.volume() - 600.0).abs() < 1e-6,
            "inward offset volume {} != 600",
            inw.volume()
        );
        assert!(
            (inw.centroid() - centre).length() < 1e-9,
            "inward offset centroid {}",
            inw.centroid()
        );
    }

    /// The rebuilt boundary follows the offset surface: every boundary
    /// edge's 3D curve lies in its face's offset plane.  A 10-box offset by
    /// 2 has its faces at -2 and 12, so each edge point carries that face's
    /// coordinate (before the rebuild the edges stayed at 0 and 10).
    #[test]
    fn offset_boundary_edges_follow_the_offset_surface() {
        let b = Body::box_solid(10.0, 10.0, 10.0).expect("box");
        let out = b.offset_surface(2.0).expect("offset builds");

        let mut checked = 0;
        let occ = out.occurrences().expect("occ table");
        for fo in &occ.faces {
            let Some(crate::geom_value::SurfaceValue::Plane { origin, normal, .. }) =
                out.occurrence_face_surface_value(*fo).ok().flatten()
            else {
                continue;
            };
            let n = normal.normalize_or_zero();
            let d = origin.dot(n);
            let samples = out
                .occurrence_face_boundary_samples(*fo, 8)
                .unwrap_or_default();
            for loop_pts in &samples {
                for p in loop_pts {
                    assert!(
                        (p.dot(n) - d).abs() < 1e-6,
                        "a boundary point {p:?} is off its offset plane (p.n = {} vs {d})",
                        p.dot(n)
                    );
                    checked += 1;
                }
            }
        }
        assert!(checked > 0, "the offset box carries boundary edges");
    }

    /// A smooth closed body keeps its smooth chain: a sphere's faces meet
    /// along a seam, both lift onto the SAME offset sphere, so the seam
    /// stays one shared edge and the offset is a closed solid again
    /// (r 5 -> 7, volume 4/3 pi 343).
    #[test]
    fn offset_sphere_keeps_its_smooth_seam_and_grows() {
        let s = Body::sphere(DVec3::ZERO, 5.0).expect("sphere");
        let v0 = s.volume();
        let expected0 = 4.0 / 3.0 * std::f64::consts::PI * 125.0;
        assert!((v0 - expected0).abs() < 1e-6, "sphere volume {v0} != {expected0}");

        let out = s.offset_surface(2.0).expect("offset builds");
        let v1 = out.volume();
        let expected1 = 4.0 / 3.0 * std::f64::consts::PI * 343.0;
        assert!(
            (v1 - expected1).abs() < 1e-6,
            "offset sphere volume {v1} != {expected1} (the seam split)"
        );
    }

    /// A pick whose faces CLOSE UP is promoted to a SOLID (SolidCraft's
    /// `ShellCondition::Closed` arm). A sphere's face carries a closed seam
    /// (the seam edge occurs twice) and degenerated pole edges, all of which
    /// lift onto the SAME offset sphere, so the pick closes: one solid of
    /// volume 4/3 pi 343. A box's sharp edges come apart (each face lifts its
    /// own copy of the edge), so its pick stays a shell body. The promotion
    /// wraps the extracted shell without re-walking it, so the volume is the
    /// same divergence integral the shell read.
    #[test]
    fn offset_closed_pick_is_promoted_to_a_solid() {
        let s = Body::sphere(DVec3::ZERO, 5.0).expect("sphere");
        let out = s.offset_surface(2.0).expect("offset builds");
        assert_eq!(out.nb_solids(), 1, "the closed pick becomes a solid");
        assert_eq!(out.face_count(), s.face_count(), "every face rides along");
        assert!(
            (out.volume() - 4.0 / 3.0 * std::f64::consts::PI * 343.0).abs() < 1e-6,
            "promoted solid volume {} != 4/3 pi 343",
            out.volume()
        );

        // A box's faces meet at SHARP edges: the offset lifts each face's
        // copy of the edge differently, so the faces come apart and the pick
        // does not close (SolidCraft's `planes_move_and_sharp_edges_come_apart`).
        let b = Body::box_solid(10.0, 10.0, 10.0).expect("box");
        let box_out = b.offset_surface(2.0).expect("offset builds");
        assert_eq!(box_out.nb_solids(), 0, "the sharp-edged pick stays a shell body");
        assert_eq!(box_out.face_count(), 6, "the six faces ride along");

        // A one-face pick of a box is open too: a lone plane is a shell body.
        let open = b.offset_faces(&[0], 2.0).expect("offset builds");
        assert_eq!(open.nb_solids(), 0, "an open pick stays a shell body");
        assert_eq!(open.face_count(), 1, "only the picked face rides along");
    }

    /// The gates: offset_surface refuses a zero / non-finite distance and a
    /// body carrying no faces.
    #[test]
    fn offset_surface_gates() {
        let plate = plate();
        assert!(matches!(
            plate.offset_surface(0.0),
            Err(GeometryError::Invalid(_))
        ));
        assert!(matches!(
            plate.offset_surface(f64::NAN),
            Err(GeometryError::Invalid(_))
        ));
        assert!(matches!(
            plate.offset_surface(f64::INFINITY),
            Err(GeometryError::Invalid(_))
        ));

        let empty = Body::empty();
        assert!(matches!(
            empty.offset_surface(1.0),
            Err(GeometryError::Invalid(_))
        ));
    }

    /// The gates: knit refuses an empty set, non-positive tolerance, solid
    /// inputs, and face-less inputs.
    #[test]
    fn knit_gates() {
        assert!(matches!(Body::knit(&[], 1e-6), Err(GeometryError::Invalid(_))));
        assert!(matches!(
            Body::knit(&[plate()], 0.0),
            Err(GeometryError::Invalid(_))
        ));
        assert!(matches!(
            Body::knit(&[plate()], f64::NAN),
            Err(GeometryError::Invalid(_))
        ));

        let solid = Body::box_solid(10.0, 10.0, 10.0).unwrap();
        assert!(matches!(
            Body::knit(&[solid], 1e-6),
            Err(GeometryError::Invalid(_))
        ));
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn offset_solid_grows_and_shrinks_the_box_on_both_backends() {
        for body in [
            Body::box_solid(10.0, 6.0, 8.0).expect("OCCT box"),
            Body::solidcore_box(10.0, 6.0, 8.0).expect("solidcore box"),
        ] {
            let backend = if body.is_solidcore() { "solidcore" } else { "occt" };
            let grown = body
                .offset_solid(1.0)
                .unwrap_or_else(|e| panic!("{backend}: grow failed: {e}"));
            assert_eq!(grown.nb_solids(), 1, "{backend}: grown solid");
            assert!(
                (grown.volume() - 960.0).abs() < 1e-3,
                "{backend}: grown volume {} vs 960",
                grown.volume()
            );
            let [mn, mx] = grown.bounding_box().expect("bbox");
            assert!(
                mn.distance(DVec3::new(-1.0, -1.0, -1.0)) < 1e-4
                    && mx.distance(DVec3::new(11.0, 7.0, 9.0)) < 1e-4,
                "{backend}: grown bbox {mn:?}..{mx:?}"
            );
            let shrunk = body
                .offset_solid(-1.0)
                .unwrap_or_else(|e| panic!("{backend}: shrink failed: {e}"));
            assert_eq!(shrunk.nb_solids(), 1, "{backend}: shrunk solid");
            assert!(
                (shrunk.volume() - 192.0).abs() < 1e-3,
                "{backend}: shrunk volume {} vs 192",
                shrunk.volume()
            );
            assert!(
                (body.volume() - 480.0).abs() < 1e-6,
                "{backend}: input body untouched"
            );
        }
    }

    #[test]
    fn offset_solid_gates() {
        let solid = Body::box_solid(10.0, 10.0, 10.0).unwrap();
        for bad in [0.0, f64::NAN, f64::INFINITY, 1e6] {
            assert!(
                matches!(solid.offset_solid(bad), Err(GeometryError::Invalid(_))),
                "distance {bad}"
            );
        }
        assert!(matches!(
            plate().offset_solid(1.0),
            Err(GeometryError::Invalid(_))
        ));
    }
}

#[cfg(test)]
mod patch_profiles_tests {
    use super::*;
    use glam::DVec3;

    fn square(side: f64, ox: f64, oy: f64) -> Vec<ProfileSegment> {
        let (x, y) = (ox, oy);
        vec![
            ProfileSegment::Line { p0: DVec3::new(x, y, 0.0), p1: DVec3::new(x + side, y, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(x + side, y, 0.0), p1: DVec3::new(x + side, y + side, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(x + side, y + side, 0.0), p1: DVec3::new(x, y + side, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(x, y + side, 0.0), p1: DVec3::new(x, y, 0.0) },
        ]
    }

    fn circle(radius: f64, cx: f64, cy: f64) -> Vec<ProfileSegment> {
        let tau = std::f64::consts::TAU;
        vec![ProfileSegment::Arc {
            p0: DVec3::new(cx + radius, cy, 0.0),
            p1: DVec3::new(cx + radius, cy, 0.0),
            center: DVec3::new(cx, cy, 0.0),
            normal: DVec3::Z,
            x_dir: DVec3::X,
            y_dir: DVec3::Y,
            radius,
            t0: 0.0,
            t1: tau,
        }]
    }

    /// A 10x10 square with a radius-2 hole: the face area is 100 - 4*pi.
    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn patch_profiles_subtracts_the_hole() {
        let face = Body::patch_profiles(&[square(10.0, 0.0, 0.0), circle(2.0, 5.0, 5.0)])
            .expect("patch with a hole");
        assert_eq!(face.face_count(), 1, "one face with a hole");
        let area = face.area();
        let want = 100.0 - 4.0 * std::f64::consts::PI;
        assert!((area - want).abs() < 1e-6, "area {area} != {want}");
    }

    /// One profile behaves exactly like `patch_profile`.
    #[test]
    fn patch_profiles_with_one_profile_matches_patch_profile() {
        let face = Body::patch_profiles(&[square(10.0, 0.0, 0.0)]).expect("patch");
        assert_eq!(face.face_count(), 1);
        assert!((face.area() - 100.0).abs() < 1e-9);
    }

    /// An open inner profile is refused.
    #[test]
    fn patch_profiles_refuses_an_open_inner_loop() {
        let open = vec![
            ProfileSegment::Line { p0: DVec3::ZERO, p1: DVec3::new(1.0, 0.0, 0.0) },
            ProfileSegment::Line { p0: DVec3::new(1.0, 0.0, 0.0), p1: DVec3::new(1.0, 1.0, 0.0) },
        ];
        assert!(Body::patch_profiles(&[square(10.0, 0.0, 0.0), open]).is_err());
    }
}
