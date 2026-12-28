//! The dress-up engines (the OCCT chain's rich forms the simple
//! fillet/chamfer/hollow doors do not cover): the variable-radius fillet,
//! the asymmetric / distance-angle chamfer, the thick-solid shell, the
//! draft-angle depouille and the guided pipe shell. Each door takes the
//! parent body plus the feature-resolved OCCURRENCE ordinals, lowers them
//! inside (shared located instances refused — dressing a shared TShape
//! would silently affect every placement), and hosts the kernel builder
//! chain. The builders signal OCCT `Standard_Failure` raises as panics —
//! every build runs under `catch_unwind` so a failure is a structured
//! error, never a stopped rebuild (the fail-continue contract).
//!
//! The kernel forms live here at the facade (B 类): the engines are
//! backend work; the Thrivima arms answer `BackendUnsupported` until
//! their engines land (the gap ledger).

use glam::DVec3;

use crate::Body;

fn shared_refusal(op: &str, kind: &str, idx: usize, instances: usize) -> crate::GeometryError {
    crate::GeometryError::SharedInstance(format!(
        "{op}: {kind} occurrence {idx} is a shared located instance ({instances} placements share this TShape)"
    ))
}

// ── The OcctRust arms' occurrence lowering (the Thrivima occurrence
// table + the nth-shape walkers; the shared-instance refusal identical
// to the OCCT arm).

fn rust_lower_edges(
    op: &str,
    body: &Body,
    ordinals: &[usize],
) -> crate::Result<Vec<occt_topo::Shape>> {
    let occ = body
        .occurrences()
        .map_err(|e| crate::GeometryError::Failed(format!("{op}: the occurrence table: {e}")))?;
    let payload_roots = body.thrivima_roots();
    let mut out = Vec::with_capacity(ordinals.len());
    for &idx in ordinals {
        let eo = occ
            .get(crate::topology::ElemKind::Edge, idx)
            .ok_or_else(|| {
                crate::GeometryError::Failed(format!(
                    "{op}: edge occurrence {idx} does not exist in the parent result"
                ))
            })?;
        let instances = occ.instance_count(crate::topology::ElemKind::Edge, eo.tshape_addr);
        if instances > 1 {
            return Err(shared_refusal(op, "edge", idx, instances));
        }
        // The builder identifies an edge by the sub-shape AS IT STANDS IN THE
        // BODY, including the ORIGINAL TopLoc_Location chain. A body built
        // with a location (a box at a corner, a placed primitive) needs that
        // placement on the sub-shape, or the builder's unplaced copy cannot
        // find it ("an edge or face that is not of the shape").
        let edge =
            crate::thrivima_bridge::thrivima_nth_occurrence_located(&payload_roots, eo.tshape_idx)
                .ok_or_else(|| {
                    crate::GeometryError::Failed(format!(
                        "{op}: edge occurrence {idx} does not address an edge"
                    ))
                })?;
        out.push(edge);
    }
    Ok(out)
}

fn rust_lower_faces(
    op: &str,
    body: &Body,
    ordinals: &[usize],
) -> crate::Result<Vec<occt_topo::Shape>> {
    let occ = body
        .occurrences()
        .map_err(|e| crate::GeometryError::Failed(format!("{op}: the occurrence table: {e}")))?;
    let payload_roots = body.thrivima_roots();
    let mut out = Vec::with_capacity(ordinals.len());
    for &idx in ordinals {
        let fo = occ
            .get(crate::topology::ElemKind::Face, idx)
            .ok_or_else(|| {
                crate::GeometryError::Failed(format!(
                    "{op}: face occurrence {idx} does not exist in the parent result"
                ))
            })?;
        let instances = occ.instance_count(crate::topology::ElemKind::Face, fo.tshape_addr);
        if instances > 1 {
            return Err(shared_refusal(op, "face", idx, instances));
        }
        let shape =
            crate::thrivima_bridge::thrivima_nth_occurrence_located(&payload_roots, fo.tshape_idx)
                .ok_or_else(|| {
                    crate::GeometryError::Failed(format!(
                        "{op}: face occurrence {idx} does not address a face"
                    ))
                })?;
        out.push(shape);
    }
    Ok(out)
}

fn rust_has_geometry(roots: &[occt_topo::Shape]) -> bool {
    roots.iter().any(|r| {
        crate::thrivima_bridge::walk_shape_kinds(r)
            .iter()
            .any(|k| *k == crate::topology::TopoKind::Face)
    })
}

impl Body {
    /// The body's Thrivima payload roots (the OcctRust arms' engine
    /// input; an empty vec for any other repr).
    pub fn thrivima_roots(&self) -> Vec<occt_topo::Shape> {
        if !self.is_occt_rust() {
            return Vec::new();
        }
        crate::repr::lock_occt_rust(self).roots.clone()
    }
}

impl Body {
    /// The dress-up fillet: uniform radius via the kernel helper, the
    /// variable-radius law (per-edge (u, r) samples, relative abscissa in
    /// [0, 1]) via the aligned builder — `variable` maps edge POSITION in
    /// `edge_occurrences` to its (u, r) law; a one-sample law is the
    /// constant `Add(R, E)` form.
    pub fn occt_dressup_fillet(
        &self,
        op: &str,
        edge_occurrences: &[usize],
        variable: &[(usize, Vec<(f64, f64)>)],
        base_radius: f64,
    ) -> crate::Result<Body> {
        self.occt_rust_dressup_fillet(op, edge_occurrences, variable, base_radius)
    }

    /// The dress-up chamfer: the symmetric form (one distance), the
    /// asymmetric two-distance form (`Add(Dis1, Dis2, E, F)` — Dis1 rides
    /// the side face, Dis2 the opposite) or the distance-angle form
    /// (`AddDA(Dis, Angle, E, F)` — the angle in radians against the side
    /// face). `side_face_occurrence` is required by the asymmetric /
    /// distance-angle forms (validated by the caller).
    pub fn occt_dressup_chamfer(
        &self,
        op: &str,
        edge_occurrences: &[usize],
        distance: f64,
        distance2: Option<f64>,
        angle_deg: Option<f64>,
        side_face_occurrence: Option<usize>,
    ) -> crate::Result<Body> {
        self.occt_rust_dressup_chamfer(
            op,
            edge_occurrences,
            distance,
            distance2,
            angle_deg,
            side_face_occurrence,
        )
    }

    /// The dress-up shell: `MakeThickSolidByJoin` — the closing faces are
    /// removed, the remaining faces offset INWARD by the wall thickness
    /// (the classic shell — the positive wall passes as a negative offset
    /// value; `outward` flips the sign).
    pub fn occt_dressup_shell(
        &self,
        op: &str,
        closing_face_occurrences: &[usize],
        thickness: f64,
        outward: bool,
    ) -> crate::Result<Body> {
        self.occt_rust_dressup_shell(op, closing_face_occurrences, thickness, outward)
    }

    /// The dress-up draft (depouille): per-face `Add(face, pull, angle,
    /// neutral plane)` with an AddDone check per face, then Build.
    pub fn occt_dressup_draft(
        &self,
        op: &str,
        face_occurrences: &[usize],
        angle: f64,
        neutral_point: DVec3,
        neutral_normal: DVec3,
        pull: DVec3,
    ) -> crate::Result<Body> {
        self.occt_rust_dressup_draft(
            op,
            face_occurrences,
            angle,
            neutral_point,
            neutral_normal,
            pull,
        )
    }

    /// The non-rigid transform (the OCCT GTransform pole walk — scaling
    /// about the authored center restricts the surfaces to BSpline; the
    /// rigid case rides the body's own apply_transform). `copy` keeps the
    /// original alongside the scaled body.
    pub fn occt_gtransform(&self, m: glam::DAffine3, copy: bool) -> crate::Result<Body> {
        let roots = self.thrivima_roots();
        let m3 = m.matrix3;
        let s = m3.col(0).length();
        let tol = 1.0e-9 * s.max(1.0);
        let similarity = s > 1.0e-12
            && (m3.col(1).length() - s).abs() <= tol
            && (m3.col(2).length() - s).abs() <= tol
            && m3.col(0).dot(m3.col(1)).abs() <= tol
            && m3.col(0).dot(m3.col(2)).abs() <= tol
            && m3.col(1).dot(m3.col(2)).abs() <= tol;
        let mut out_roots = Vec::with_capacity(roots.len());
        if similarity {
            let mut trsf = occt_gp::Trsf::default();
            trsf.set_values(
                m3.x_axis.x, m3.y_axis.x, m3.z_axis.x, m.translation.x,
                m3.x_axis.y, m3.y_axis.y, m3.z_axis.y, m.translation.y,
                m3.x_axis.z, m3.y_axis.z, m3.z_axis.z, m.translation.z,
            )
            .map_err(|e| crate::GeometryError::Failed(format!("scale: trsf: {e}")))?;
            for root in &roots {
                let t = match occt_brepbuilder2::modifier::api::Transform::new(root, &trsf, false) {
                    Ok(t) if t.is_done() => t.shape().expect("transform done").clone(),
                    Ok(_) => {
                        return Err(crate::GeometryError::Failed(
                            "scale: the transform modifier did not converge".into(),
                        ))
                    }
                    Err(e) => {
                        return Err(crate::GeometryError::Failed(format!("scale: {e}")))
                    }
                };
                out_roots.push(t);
            }
        } else {
            let mut g = occt_gp::GTrsf::new();
            for r in 0..3 {
                for c in 0..3 {
                    g.set_value(r + 1, c + 1, m3.col(c as usize)[r as usize]).map_err(|e| {
                        crate::GeometryError::Failed(format!("scale: gtrsf: {e}"))
                    })?;
                }
                g.set_value(r + 1, 4, m.translation[r as usize]).map_err(|e| {
                    crate::GeometryError::Failed(format!("scale: gtrsf: {e}"))
                })?;
            }
            out_roots = crate::thrivima_affine::affine_transform(&roots, &g)?;
        }
        let body = crate::occt_payload::body_from_thrivima(out_roots);
        if copy {
            return Ok(crate::Body::compound(&[self.deep_clone(), body]));
        }
        Ok(body)
    }

    /// The Thrivima draft engine: the occt-offset DraftAngle port (the
    /// per-face Add + AddDone checks and the pull/neutral-plane contract
    /// identical to the OCCT arm).
    fn occt_rust_dressup_draft(
        &self,
        op: &str,
        face_occurrences: &[usize],
        angle: f64,
        neutral_point: DVec3,
        neutral_normal: DVec3,
        pull: DVec3,
    ) -> crate::Result<Body> {
        use occt_offset::api::draft_angle::DraftAngle;
        let neutral_plane = occt_gp::Pln::from_pnt_dir(
            occt_gp::Pnt::new(neutral_point.x, neutral_point.y, neutral_point.z),
            occt_gp::Dir::new(neutral_normal.x, neutral_normal.y, neutral_normal.z)
                .map_err(|e| crate::GeometryError::Failed(format!("{op}: neutral plane normal: {e}")))?,
        );
        let roots = self.thrivima_roots();
        let faces = rust_lower_faces(op, self, face_occurrences)?;
        let shape = match roots.len() {
            1 => roots[0].clone(),
            _ => {
                let b = occt_topo::Builder;
                let compound = b.make_compound();
                for x in &roots {
                    let _ = b.add(compound.as_shape(), x);
                }
                compound.into_shape()
            }
        };
        let mut draft = DraftAngle::new(&shape);
        let pull_n = pull.normalize_or_zero();
        let pull_dir = occt_gp::Dir::new(pull_n.x, pull_n.y, pull_n.z)
            .map_err(|e| crate::GeometryError::Failed(format!("{op}: pull direction: {e}")))?;
        for shape in &faces {
            let face = occt_topo::Face::try_from(shape.clone()).map_err(|_| {
                crate::GeometryError::Failed(format!(
                    "{op}: an occurrence does not address a face"
                ))
            })?;
            draft.add(&face, pull_dir.clone(), angle, neutral_plane.clone(), true);
            if !draft.add_done() {
                return Err(crate::GeometryError::Failed(format!(
                    "{op}: the builder rejected a face (AddDone false; check the face is planar and the angle/neutral plane are consistent)"
                )));
            }
        }
        let built = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            draft.build();
        }));
        if built.is_err() {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: kernel failed to construct the drafted solid"
            )));
        }
        let result = draft
            .perform()
            .map_err(|e| crate::GeometryError::Failed(format!("{op}: DraftAngle: {e}")))?;
        let out_roots = vec![result];
        if !rust_has_geometry(&out_roots) {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: the builder produced an empty shape"
            )));
        }
        Ok(crate::occt_payload::body_from_thrivima(out_roots))
    }

    /// The Thrivima remove-faces engine: the occt-bop RemoveFeatures port
    /// over the OcctRust payload (the unable-to-remove passthrough gate
    /// identical to the OCCT arm's).
    fn occt_rust_dressup_remove_faces(
        &self,
        op: &str,
        face_occurrences: &[usize],
    ) -> crate::Result<Body> {
        use occt_bop::bopalgo::remove_features::RemoveFeatures;
        let roots = self.thrivima_roots();
        let removing = rust_lower_faces(op, self, face_occurrences)?;
        let shape = match roots.len() {
            1 => roots[0].clone(),
            _ => {
                let b = occt_topo::Builder;
                let compound = b.make_compound();
                for x in &roots {
                    let _ = b.add(compound.as_shape(), x);
                }
                compound.into_shape()
            }
        };
        let mut remover = RemoveFeatures::new();
        remover.set_shape(shape);
        remover.add_faces_to_remove(removing.clone());
        let performed = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            remover.perform();
        }));
        if performed.is_err() {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: kernel raised during perform"
            )));
        }
        if remover.has_errors() {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: kernel reported errors (the remaining faces may not close the cavity)"
            )));
        }
        let result_shape = remover.shape().clone();
        let out_roots = vec![result_shape];
        // The unable-to-remove passthrough gate: the removed faces'
        // TShape addresses appearing in the result is the passthrough
        // signature (the Thrivima shapes carry no pool, so the identity
        // check rides the TShape addresses).
        let removed_addrs: std::collections::HashSet<u64> = removing
            .iter()
            .map(|s| s.tshape_addr() as u64)
            .collect();
        let result_addrs: std::collections::HashSet<u64> = out_roots
            .iter()
            .flat_map(|r| crate::thrivima_bridge::walk_all_tshape_addrs(r))
            .collect();
        let still_there = removed_addrs.iter().any(|a| result_addrs.contains(a));
        if still_there {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: the kernel left the feature faces in place (the gap-fill phase is not yet aligned); the removal was not performed"
            )));
        }
        if !rust_has_geometry(&out_roots) {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: the kernel produced an empty shape"
            )));
        }
        Ok(crate::occt_payload::body_from_thrivima(out_roots))
    }

    /// The Thrivima shell engine: the occt-offset MakeThickSolidByJoin
    /// over the OcctRust payload (the closing faces removed, the
    /// remaining faces offset — the outward sign convention identical to
    /// the OCCT arm).
    fn occt_rust_dressup_shell(
        &self,
        op: &str,
        closing_face_occurrences: &[usize],
        thickness: f64,
        outward: bool,
    ) -> crate::Result<Body> {
        use occt_offset::api::make_thick_solid::MakeThickSolid;
        use occt_offset::enums::{JoinType, OffsetMode};
        let roots = self.thrivima_roots();
        let closing = rust_lower_faces(op, self, closing_face_occurrences)?;
        let shape = match roots.len() {
            1 => roots[0].clone(),
            _ => {
                let b = occt_topo::Builder;
                let compound = b.make_compound();
                for x in &roots {
                    let _ = b.add(compound.as_shape(), x);
                }
                compound.into_shape()
            }
        };
        let closing_faces: Vec<occt_topo::Face> = closing
            .into_iter()
            .map(|shape| occt_topo::Face::try_from(shape).map_err(|_| {
                crate::GeometryError::Failed(format!(
                    "{op}: a closing occurrence does not address a face"
                ))
            }))
            .collect::<std::result::Result<Vec<_>, _>>()?;
        let mut maker = MakeThickSolid::new();
        maker.make_thick_solid_by_join(
            &shape,
            &closing_faces,
            if outward { thickness } else { -thickness },
            1.0e-4,
            OffsetMode::Skin,
            false,
            false,
            JoinType::Arc,
            false,
        );
        if !maker.is_done() {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: MakeThickSolid did not produce a result"
            )));
        }
        let result = maker.shape().clone();
        let out_roots = vec![result];
        if !rust_has_geometry(&out_roots) {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: the builder produced an empty shape"
            )));
        }
        Ok(crate::occt_payload::body_from_thrivima(out_roots))
    }

    /// The Thrivima chamfer engine: the occt-fillet MakeChamfer over the
    /// OcctRust payload's edges (symmetric `Add(Dis, E)`, asymmetric
    /// `Add(Dis1, Dis2, E, F)`, distance-angle `AddDA`).
    fn occt_rust_dressup_chamfer(
        &self,
        op: &str,
        edge_occurrences: &[usize],
        distance: f64,
        distance2: Option<f64>,
        angle_deg: Option<f64>,
        side_face_occurrence: Option<usize>,
    ) -> crate::Result<Body> {
        use occt_fillet::brep_fillet_api::MakeChamfer;
        let roots = self.thrivima_roots();
        let edges = rust_lower_edges(op, self, edge_occurrences)?;
        let shape = match roots.len() {
            1 => roots[0].clone(),
            _ => {
                let b = occt_topo::Builder;
                let compound = b.make_compound();
                for x in &roots {
                    let _ = b.add(compound.as_shape(), x);
                }
                compound.into_shape()
            }
        };
        let side_face = match side_face_occurrence {
            Some(idx) => {
                let faces = rust_lower_faces(op, self, &[idx])?;
                let f = occt_topo::Face::try_from(faces[0].clone()).map_err(|_| {
                    crate::GeometryError::Failed(format!(
                        "{op}: the side face occurrence does not address a face"
                    ))
                })?;
                Some(f)
            }
            None => None,
        };
        let mut chamfer = MakeChamfer::new(shape);
        for edge in edges.iter() {
            let e = occt_topo::Edge::try_from(edge.clone()).map_err(|_| {
                crate::GeometryError::Failed(format!("{op}: an occurrence does not address an edge"))
            })?;
            if let (Some(face), Some(angle)) = (&side_face, angle_deg) {
                chamfer.add_da(distance, angle.to_radians(), &e, face);
                continue;
            }
            if let (Some(face), Some(d2)) = (&side_face, distance2) {
                chamfer.add_two_dist(distance, d2, &e, face);
                continue;
            }
            chamfer.add_sym(distance, &e);
        }
        let built = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            chamfer.build();
        }));
        if built.is_err() {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: the chamfer builder raised (Standard_Failure on the given edges)"
            )));
        }
        if !chamfer.is_done() {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: the chamfer builder did not produce a result"
            )));
        }
        let result = chamfer.shape().map_err(|e| {
            crate::GeometryError::Failed(format!("{op}: the chamfer builder failed: {e}"))
        })?;
        let out_roots = vec![result.clone()];
        if !rust_has_geometry(&out_roots) {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: the chamfer builder produced an empty shape"
            )));
        }
        Ok(crate::occt_payload::body_from_thrivima(out_roots))
    }

    /// The Thrivima fillet engine: the occt-fillet MakeFillet over the
    /// OcctRust payload's edges (the variable law rides
    /// `Add(ParAndRad, E)`; the constant form `Add(R, E)`).
    fn occt_rust_dressup_fillet(
        &self,
        op: &str,
        edge_occurrences: &[usize],
        variable: &[(usize, Vec<(f64, f64)>)],
        base_radius: f64,
    ) -> crate::Result<Body> {
        use occt_fillet::brep_fillet_api::MakeFillet;
        if !base_radius.is_finite() || base_radius <= 0.0 {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: base radius must be positive, got {base_radius}"
            )));
        }
        let roots = self.thrivima_roots();
        let edges = rust_lower_edges(op, self, edge_occurrences)?;
        let shape = {
            let single = |r: &[occt_topo::Shape]| match r.len() {
                1 => r[0].clone(),
                _ => {
                    let b = occt_topo::Builder;
                    let compound = b.make_compound();
                    for x in r {
                        let _ = b.add(compound.as_shape(), x);
                    }
                    compound.into_shape()
                }
            };
            single(&roots)
        };
        let mut mkf = MakeFillet::new(shape);
        for (pos, edge) in edges.iter().enumerate() {
            let e = occt_topo::Edge::try_from(edge.clone())
                .map_err(|_| crate::GeometryError::Failed(format!("{op}: occurrence {pos} does not address an edge")))?;
            match variable.iter().find(|spec| spec.0 == pos) {
                Some((_, points)) if points.len() == 1 => {
                    mkf.add_radius(points[0].1, &e);
                }
                Some((_, points)) => {
                    mkf.add_par_and_rad(points, &e);
                }
                None => mkf.add_radius(base_radius, &e),
            }
        }
        let built = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| mkf.build()));
        if built.is_err() {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: the fillet builder raised (Standard_Failure on the given edges)"
            )));
        }
        if !mkf.is_done() {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: the fillet builder did not produce a result"
            )));
        }
        let result = mkf.shape().map_err(|e| {
            crate::GeometryError::Failed(format!("{op}: the fillet builder failed: {e}"))
        })?;
        let out_roots = vec![result.clone()];
        if !rust_has_geometry(&out_roots) {
            return Err(crate::GeometryError::Failed(format!(
                "{op}: the fillet builder produced an empty shape"
            )));
        }
        Ok(crate::occt_payload::body_from_thrivima(out_roots))
    }

    /// The remove-faces heal (the OCCT BOPAlgo_RemoveFeatures form):
    /// connected blocks of the removed faces are healed by extending and
    /// trimming the adjacent faces, then the solids rebuild through
    /// MakerVolume. A result still carrying any removed face is the
    /// kernel's unable-to-remove passthrough — a structured failure, never
    /// a lying Ok.
    pub fn occt_dressup_remove_faces(
        &self,
        op: &str,
        face_occurrences: &[usize],
    ) -> crate::Result<Body> {
        self.occt_rust_dressup_remove_faces(op, face_occurrences)
    }

    /// The guided pipe shell (the swept-member construction's rich form):
    /// a closed polygonal profile swept along a polygonal spine, with the
    /// optional auxiliary-spine (guide) mode (`NoContact`). `make_solid`
    /// caps the ends; `false` keeps the open lateral shell (the surface
    /// sweep).
    pub fn occt_pipe_shell_guided(
        profile: &[DVec3],
        spine: &[DVec3],
        guide: Option<&[DVec3]>,
        make_solid: bool,
    ) -> crate::Result<Body> {
        crate::occt_payload::thrivima_pipe_shell_guided(profile, spine, guide, make_solid)
            .map(crate::occt_payload::OcctRustPayload::into_body)
    }
}
