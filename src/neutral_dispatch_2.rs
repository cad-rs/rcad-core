// Kernel-neutral method names for the old `solidcore_*` surface.
// The real engines stay behind the feature; these wrappers are the
// public API so downstream never names a kernel.
impl Body {
    #[cfg(feature = "kernel-solidcore")]
    pub fn join_edges_at(&self, vertices: &[usize]) -> Result<Body> {
        self.solidcore_join_edges_at(vertices)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn join_edges_at(&self, vertices: &[usize]) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "join_edges_at: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn weld_bead_meet(
        &self,
        face_a: usize,
        other: &Body,
        face_b: usize,
        leg_a: f64,
        leg_b: f64,
        sagitta: f64,
        spans: &[[f64; 2]],
    ) -> Result<Body> {
        self.solidcore_weld_bead_meet(face_a, other, face_b, leg_a, leg_b, sagitta, spans)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn weld_bead_meet(
        &self,
        face_a: usize,
        other: &Body,
        face_b: usize,
        leg_a: f64,
        leg_b: f64,
        sagitta: f64,
        spans: &[[f64; 2]],
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "weld_bead_meet: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn edge_faces_along(
        &self,
        edge: usize,
        dir: [f64; 3],
    ) -> Result<[(usize, f64); 2]> {
        self.solidcore_edge_faces_along(edge, dir)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn edge_faces_along(
        &self,
        edge: usize,
        dir: [f64; 3],
    ) -> Result<[(usize, f64); 2]> {
        Err(crate::GeometryError::BackendUnsupported(
            "edge_faces_along: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn edges_share_wedge(&self, edges: &[usize]) -> Result<bool> {
        self.solidcore_edges_share_wedge(edges)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn edges_share_wedge(&self, edges: &[usize]) -> Result<bool> {
        Err(crate::GeometryError::BackendUnsupported(
            "edges_share_wedge: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn open_edges(&self) -> Result<Vec<usize>> {
        self.solidcore_open_edges()
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn open_edges(&self) -> Result<Vec<usize>> {
        Err(crate::GeometryError::BackendUnsupported(
            "open_edges: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn delete_fillet_chain(&self, faces: &[usize]) -> Result<Body> {
        self.solidcore_delete_fillet_chain(faces)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn delete_fillet_chain(&self, faces: &[usize]) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "delete_fillet_chain: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn points_in_wall(
        &self,
        faces: [usize; 2],
        thickness: f64,
        slack: f64,
        points: &[[f64; 3]],
    ) -> Result<bool> {
        self.solidcore_points_in_wall(faces, thickness, slack, points)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn points_in_wall(
        &self,
        faces: [usize; 2],
        thickness: f64,
        slack: f64,
        points: &[[f64; 3]],
    ) -> Result<bool> {
        Err(crate::GeometryError::BackendUnsupported(
            "points_in_wall: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn split_body_by_sheet(
        &self,
        sheet: &Body,
        sheet_face: usize,
    ) -> Result<Option<(Body, Body)>> {
        self.solidcore_split_body_by_sheet(sheet, sheet_face)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn split_body_by_sheet(
        &self,
        sheet: &Body,
        sheet_face: usize,
    ) -> Result<Option<(Body, Body)>> {
        Err(crate::GeometryError::BackendUnsupported(
            "split_body_by_sheet: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn remove_faces_healing(&self, faces: &[usize]) -> Result<Body> {
        self.solidcore_remove_faces_healing(faces)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn remove_faces_healing(&self, faces: &[usize]) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "remove_faces_healing: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn remove_ring_groove(&self, faces: &[usize]) -> Result<Body> {
        self.solidcore_remove_ring_groove(faces)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn remove_ring_groove(&self, faces: &[usize]) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "remove_ring_groove: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn merge_faces(&self, keep_edges: &[usize]) -> Result<Body> {
        self.solidcore_merge_faces(keep_edges)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn merge_faces(&self, keep_edges: &[usize]) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "merge_faces: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn move_face_net(
        &self,
        face_index: usize,
        picks: CvNetPicks,
        delta: [f64; 3],
        falloff: Option<(u32, CvFalloffShape)>,
    ) -> Result<Body> {
        self.solidcore_move_face_net(face_index, picks, delta, falloff)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn move_face_net(
        &self,
        face_index: usize,
        picks: CvNetPicks,
        delta: [f64; 3],
        falloff: Option<(u32, CvFalloffShape)>,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "move_face_net: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn move_face_cvs_delta(
        &self,
        face_index: usize,
        moves: &[(usize, usize, [f64; 3])],
    ) -> Result<Body> {
        self.solidcore_move_face_cvs_delta(face_index, moves)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn move_face_cvs_delta(
        &self,
        face_index: usize,
        moves: &[(usize, usize, [f64; 3])],
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "move_face_cvs_delta: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn rebuild_surface_sheet(
        &self,
        deg_u: usize,
        deg_v: usize,
        spans_u: usize,
        spans_v: usize,
        tol: f64,
    ) -> Result<(Body, f64)> {
        self.solidcore_rebuild_surface_sheet(deg_u, deg_v, spans_u, spans_v, tol)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn rebuild_surface_sheet(
        &self,
        deg_u: usize,
        deg_v: usize,
        spans_u: usize,
        spans_v: usize,
        tol: f64,
    ) -> Result<(Body, f64)> {
        Err(crate::GeometryError::BackendUnsupported(
            "rebuild_surface_sheet: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn match_surface_plane(
        &self,
        edge: usize,
        plane_origin: DVec3,
        plane_normal: DVec3,
        order: SurfaceMatchOrder,
        rows: usize,
        blend: f64,
        held: SurfaceSeamBounds,
    ) -> Result<(Body, SurfaceSeamBounds)> {
        self.solidcore_match_surface_plane(edge, plane_origin, plane_normal, order, rows, blend, held)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn match_surface_plane(
        &self,
        edge: usize,
        plane_origin: DVec3,
        plane_normal: DVec3,
        order: SurfaceMatchOrder,
        rows: usize,
        blend: f64,
        held: SurfaceSeamBounds,
    ) -> Result<(Body, SurfaceSeamBounds)> {
        Err(crate::GeometryError::BackendUnsupported(
            "match_surface_plane: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn match_surface_edge(
        &self,
        edge: usize,
        other: &Body,
        target_edge: usize,
        order: SurfaceMatchOrder,
        rows: usize,
        blend: f64,
        held: SurfaceSeamBounds,
    ) -> Result<(Body, SurfaceSeamBounds)> {
        self.solidcore_match_surface_edge(edge, other, target_edge, order, rows, blend, held)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn match_surface_edge(
        &self,
        edge: usize,
        other: &Body,
        target_edge: usize,
        order: SurfaceMatchOrder,
        rows: usize,
        blend: f64,
        held: SurfaceSeamBounds,
    ) -> Result<(Body, SurfaceSeamBounds)> {
        Err(crate::GeometryError::BackendUnsupported(
            "match_surface_edge: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn seam_continuity(
        &self,
        edges: &[usize],
        stations: usize,
        tolerances: SeamContinuityTolerances,
    ) -> Result<SeamContinuitySummary> {
        self.solidcore_seam_continuity(edges, stations, tolerances)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn seam_continuity(
        &self,
        edges: &[usize],
        stations: usize,
        tolerances: SeamContinuityTolerances,
    ) -> Result<SeamContinuitySummary> {
        Err(crate::GeometryError::BackendUnsupported(
            "seam_continuity: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn face_surface_net(
        &self,
        face_index: usize,
        max_points: usize,
    ) -> Result<FaceSurfaceNetInfo> {
        self.solidcore_face_surface_net(face_index, max_points)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn face_surface_net(
        &self,
        face_index: usize,
        max_points: usize,
    ) -> Result<FaceSurfaceNetInfo> {
        Err(crate::GeometryError::BackendUnsupported(
            "face_surface_net: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn face_net_check(
        &self,
        face_index: usize,
        max_points: usize,
        tol: f64,
    ) -> Result<NetCheckSummary> {
        self.solidcore_face_net_check(face_index, max_points, tol)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn face_net_check(
        &self,
        face_index: usize,
        max_points: usize,
        tol: f64,
    ) -> Result<NetCheckSummary> {
        Err(crate::GeometryError::BackendUnsupported(
            "face_net_check: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn wall_pairs(
        &self,
        faces: &[usize],
        min_thickness: f64,
        max_thickness: f64,
        max_draft_degrees: f64,
        slack: f64,
        tolerance: f64,
    ) -> Result<Vec<WallPairSummary>> {
        self.solidcore_wall_pairs(faces, min_thickness, max_thickness, max_draft_degrees, slack, tolerance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn wall_pairs(
        &self,
        faces: &[usize],
        min_thickness: f64,
        max_thickness: f64,
        max_draft_degrees: f64,
        slack: f64,
        tolerance: f64,
    ) -> Result<Vec<WallPairSummary>> {
        Err(crate::GeometryError::BackendUnsupported(
            "wall_pairs: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn faces_on_one_surface(
        &self,
        faces: &[usize],
        keep_edges: &[usize],
    ) -> Result<Vec<usize>> {
        self.solidcore_faces_on_one_surface(faces, keep_edges)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn faces_on_one_surface(
        &self,
        faces: &[usize],
        keep_edges: &[usize],
    ) -> Result<Vec<usize>> {
        Err(crate::GeometryError::BackendUnsupported(
            "faces_on_one_surface: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn face_box(&self, face_index: usize) -> Result<Option<([f64; 3], [f64; 3])>> {
        self.solidcore_face_box(face_index)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn face_box(&self, face_index: usize) -> Result<Option<([f64; 3], [f64; 3])>> {
        Err(crate::GeometryError::BackendUnsupported(
            "face_box: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn surface_probe(
        &self,
        face: usize,
        point: [f64; 3],
        tolerance: f64,
    ) -> Result<SurfaceProbeSummary> {
        self.solidcore_surface_probe(face, point, tolerance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn surface_probe(
        &self,
        face: usize,
        point: [f64; 3],
        tolerance: f64,
    ) -> Result<SurfaceProbeSummary> {
        Err(crate::GeometryError::BackendUnsupported(
            "surface_probe: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn ray_hits(
        &self,
        origin: [f64; 3],
        direction: [f64; 3],
    ) -> Result<Vec<RayHitSummary>> {
        self.solidcore_ray_hits(origin, direction)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn ray_hits(
        &self,
        origin: [f64; 3],
        direction: [f64; 3],
    ) -> Result<Vec<RayHitSummary>> {
        Err(crate::GeometryError::BackendUnsupported(
            "ray_hits: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn inner_corner_edges(&self) -> Result<Vec<InnerCornerEdge>> {
        self.solidcore_inner_corner_edges()
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn inner_corner_edges(&self) -> Result<Vec<InnerCornerEdge>> {
        Err(crate::GeometryError::BackendUnsupported(
            "inner_corner_edges: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn tangent_edges(
        &self,
        edges: &[usize],
        angle_rad: f64,
    ) -> Result<TangentChainSummary> {
        self.solidcore_tangent_edges(edges, angle_rad)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn tangent_edges(
        &self,
        edges: &[usize],
        angle_rad: f64,
    ) -> Result<TangentChainSummary> {
        Err(crate::GeometryError::BackendUnsupported(
            "tangent_edges: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn tangent_faces(
        &self,
        faces: &[usize],
        angle_rad: f64,
    ) -> Result<TangentChainSummary> {
        self.solidcore_tangent_faces(faces, angle_rad)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn tangent_faces(
        &self,
        faces: &[usize],
        angle_rad: f64,
    ) -> Result<TangentChainSummary> {
        Err(crate::GeometryError::BackendUnsupported(
            "tangent_faces: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn edge_end(
        &self,
        point: [f64; 3],
        direction: [f64; 3],
        tolerance: f64,
    ) -> Result<EdgeEndSummary> {
        self.solidcore_edge_end(point, direction, tolerance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn edge_end(
        &self,
        point: [f64; 3],
        direction: [f64; 3],
        tolerance: f64,
    ) -> Result<EdgeEndSummary> {
        Err(crate::GeometryError::BackendUnsupported(
            "edge_end: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn facing_planes(
        &self,
        face_a: usize,
        face_b: usize,
    ) -> Result<Option<FacingPlanesSummary>> {
        self.solidcore_facing_planes(face_a, face_b)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn facing_planes(
        &self,
        face_a: usize,
        face_b: usize,
    ) -> Result<Option<FacingPlanesSummary>> {
        Err(crate::GeometryError::BackendUnsupported(
            "facing_planes: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn drafted_planes(
        &self,
        face_a: usize,
        face_b: usize,
    ) -> Result<Option<DraftedPlanesSummary>> {
        self.solidcore_drafted_planes(face_a, face_b)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn drafted_planes(
        &self,
        face_a: usize,
        face_b: usize,
    ) -> Result<Option<DraftedPlanesSummary>> {
        Err(crate::GeometryError::BackendUnsupported(
            "drafted_planes: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn edge_span_lengths(
        &self,
        edge: usize,
        spans: &[(f64, f64)],
    ) -> Result<Vec<f64>> {
        self.solidcore_edge_span_lengths(edge, spans)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn edge_span_lengths(
        &self,
        edge: usize,
        spans: &[(f64, f64)],
    ) -> Result<Vec<f64>> {
        Err(crate::GeometryError::BackendUnsupported(
            "edge_span_lengths: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn edge_comb(&self, edge: usize, teeth: usize) -> Result<Vec<EdgeCombTooth>> {
        self.solidcore_edge_comb(edge, teeth)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn edge_comb(&self, edge: usize, teeth: usize) -> Result<Vec<EdgeCombTooth>> {
        Err(crate::GeometryError::BackendUnsupported(
            "edge_comb: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn face_net(&self, face_index: usize) -> Result<SurfaceNetSummary> {
        self.solidcore_face_net(face_index)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn face_net(&self, face_index: usize) -> Result<SurfaceNetSummary> {
        Err(crate::GeometryError::BackendUnsupported(
            "face_net: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn face_net_points(&self, face_index: usize) -> Result<Vec<[f64; 3]>> {
        self.solidcore_face_net_points(face_index)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn face_net_points(&self, face_index: usize) -> Result<Vec<[f64; 3]>> {
        Err(crate::GeometryError::BackendUnsupported(
            "face_net_points: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn heal_tolerance_preview(&self) -> Result<HealToleranceSummary> {
        self.solidcore_heal_tolerance_preview()
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn heal_tolerance_preview(&self) -> Result<HealToleranceSummary> {
        Err(crate::GeometryError::BackendUnsupported(
            "heal_tolerance_preview: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn heal_mode_preview(
        &self,
        mode: &str,
        max_gap: f64,
    ) -> Result<HealModePreview> {
        self.solidcore_heal_mode_preview(mode, max_gap)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn heal_mode_preview(
        &self,
        mode: &str,
        max_gap: f64,
    ) -> Result<HealModePreview> {
        Err(crate::GeometryError::BackendUnsupported(
            "heal_mode_preview: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn check(&self, level: &str) -> Result<CheckSummary> {
        self.solidcore_check(level)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn check(&self, level: &str) -> Result<CheckSummary> {
        Err(crate::GeometryError::BackendUnsupported(
            "check: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn fold_point(
        &self,
        face_index: usize,
        depth: f64,
        target: f64,
        flat: [f64; 2],
        at: f64,
    ) -> Result<[f64; 3]> {
        self.solidcore_fold_point(face_index, depth, target, flat, at)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn fold_point(
        &self,
        face_index: usize,
        depth: f64,
        target: f64,
        flat: [f64; 2],
        at: f64,
    ) -> Result<[f64; 3]> {
        Err(crate::GeometryError::BackendUnsupported(
            "fold_point: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn develop_faces_sheet(
        &self,
        faces: &[usize],
        depth: f64,
        target: f64,
    ) -> Result<Body> {
        self.solidcore_develop_faces_sheet(faces, depth, target)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn develop_faces_sheet(
        &self,
        faces: &[usize],
        depth: f64,
        target: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "develop_faces_sheet: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn develop_faces(
        &self,
        faces: &[usize],
        depth: f64,
        target: f64,
    ) -> Result<Vec<DevelopFaceEntry>> {
        self.solidcore_develop_faces(faces, depth, target)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn develop_faces(
        &self,
        faces: &[usize],
        depth: f64,
        target: f64,
    ) -> Result<Vec<DevelopFaceEntry>> {
        Err(crate::GeometryError::BackendUnsupported(
            "develop_faces: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn develop_face_sheet(
        &self,
        face_index: usize,
        depth: f64,
        target: f64,
    ) -> Result<Body> {
        self.solidcore_develop_face_sheet(face_index, depth, target)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn develop_face_sheet(
        &self,
        face_index: usize,
        depth: f64,
        target: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "develop_face_sheet: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn develop_face(
        &self,
        face_index: usize,
        depth: f64,
        target: f64,
    ) -> Result<DevelopSummary> {
        self.solidcore_develop_face(face_index, depth, target)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn develop_face(
        &self,
        face_index: usize,
        depth: f64,
        target: f64,
    ) -> Result<DevelopSummary> {
        Err(crate::GeometryError::BackendUnsupported(
            "develop_face: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn mirror_symmetric(&self, origin: DVec3, normal: DVec3) -> Result<bool> {
        self.solidcore_mirror_symmetric(origin, normal)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn mirror_symmetric(&self, origin: DVec3, normal: DVec3) -> Result<bool> {
        Err(crate::GeometryError::BackendUnsupported(
            "mirror_symmetric: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn like_features(&self) -> Result<Vec<RoundFeatureGroup>> {
        self.solidcore_like_features()
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn like_features(&self) -> Result<Vec<RoundFeatureGroup>> {
        Err(crate::GeometryError::BackendUnsupported(
            "like_features: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn heal(&self) -> Result<Body> {
        self.solidcore_heal()
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn heal(&self) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "heal: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn heal_gaps(&self, max_gap: f64) -> Result<Body> {
        self.solidcore_heal_gaps(max_gap)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn heal_gaps(&self, max_gap: f64) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "heal_gaps: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn heal_curve_cusps(&self) -> Result<Body> {
        self.solidcore_heal_curve_cusps()
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn heal_curve_cusps(&self) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "heal_curve_cusps: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn heal_periodic_seams(&self) -> Result<Body> {
        self.solidcore_heal_periodic_seams()
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn heal_periodic_seams(&self) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "heal_periodic_seams: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn swept_volume(&self, motion: &SweptMotion) -> Result<Body> {
        self.solidcore_swept_volume(motion)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn swept_volume(&self, motion: &SweptMotion) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "swept_volume: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn mirrored(
        &self,
        plane_origin: DVec3,
        plane_normal: DVec3,
    ) -> Result<Body> {
        self.solidcore_mirrored(plane_origin, plane_normal)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn mirrored(
        &self,
        plane_origin: DVec3,
        plane_normal: DVec3,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "mirrored: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn fillet(&self, edge_indices: &[usize], radius: f64) -> Result<Body> {
        self.solidcore_fillet(edge_indices, radius)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn fillet(&self, edge_indices: &[usize], radius: f64) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "fillet: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn chamfer(&self, edge_indices: &[usize], distance: f64) -> Result<Body> {
        self.solidcore_chamfer(edge_indices, distance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn chamfer(&self, edge_indices: &[usize], distance: f64) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "chamfer: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn chamfer_asymmetric(
        &self,
        edge_indices: &[usize],
        face_index: usize,
        distance: f64,
        distance2: f64,
    ) -> Result<Body> {
        self.solidcore_chamfer_asymmetric(edge_indices, face_index, distance, distance2)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn chamfer_asymmetric(
        &self,
        edge_indices: &[usize],
        face_index: usize,
        distance: f64,
        distance2: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "chamfer_asymmetric: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn chamfer_distance_angle(
        &self,
        edge_indices: &[usize],
        face_index: usize,
        distance: f64,
        angle: f64,
    ) -> Result<Body> {
        self.solidcore_chamfer_distance_angle(edge_indices, face_index, distance, angle)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn chamfer_distance_angle(
        &self,
        edge_indices: &[usize],
        face_index: usize,
        distance: f64,
        angle: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "chamfer_distance_angle: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn shell(
        &self,
        thickness: f64,
        open_face_indices: &[usize],
    ) -> Result<Body> {
        self.solidcore_shell(thickness, open_face_indices)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn shell(
        &self,
        thickness: f64,
        open_face_indices: &[usize],
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "shell: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn fillet_sheets(
        &self,
        other: &Body,
        section: SheetFilletSection,
        trim: bool,
        tolerance: f64,
        stations: usize,
        seam: SeamContinuityTolerances,
    ) -> Result<(Body, Option<(Body, Body)>)> {
        self.solidcore_fillet_sheets(other, section, trim, tolerance, stations, seam)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn fillet_sheets(
        &self,
        other: &Body,
        section: SheetFilletSection,
        trim: bool,
        tolerance: f64,
        stations: usize,
        seam: SeamContinuityTolerances,
    ) -> Result<(Body, Option<(Body, Body)>)> {
        Err(crate::GeometryError::BackendUnsupported(
            "fillet_sheets: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn blend_sheet_edges(
        &self,
        edge: usize,
        other: &Body,
        other_edge: usize,
        continuity_a: BlendContinuity,
        continuity_b: BlendContinuity,
        stations: usize,
        crown: [f64; 2],
        tolerance: f64,
        seam: SeamContinuityTolerances,
    ) -> Result<Body> {
        self.solidcore_blend_sheet_edges(edge, other, other_edge, continuity_a, continuity_b, stations, crown, tolerance, seam)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn blend_sheet_edges(
        &self,
        edge: usize,
        other: &Body,
        other_edge: usize,
        continuity_a: BlendContinuity,
        continuity_b: BlendContinuity,
        stations: usize,
        crown: [f64; 2],
        tolerance: f64,
        seam: SeamContinuityTolerances,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "blend_sheet_edges: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn fillet_crossing(
        &self,
        other: &Body,
        sides: [SheetSide; 2],
        section: SheetFilletSection,
        trim: bool,
        tolerance: f64,
        stations: usize,
        seam: SeamContinuityTolerances,
    ) -> Result<(Body, Option<(Body, Body)>)> {
        self.solidcore_fillet_crossing(other, sides, section, trim, tolerance, stations, seam)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn fillet_crossing(
        &self,
        other: &Body,
        sides: [SheetSide; 2],
        section: SheetFilletSection,
        trim: bool,
        tolerance: f64,
        stations: usize,
        seam: SeamContinuityTolerances,
    ) -> Result<(Body, Option<(Body, Body)>)> {
        Err(crate::GeometryError::BackendUnsupported(
            "fillet_crossing: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn extend_sheet_edges_with_continuation(
        &self,
        edge_indices: &[usize],
        distance: f64,
        continuation: ExtendContinuation,
    ) -> Result<Body> {
        self.solidcore_extend_sheet_edges_with_continuation(edge_indices, distance, continuation)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn extend_sheet_edges_with_continuation(
        &self,
        edge_indices: &[usize],
        distance: f64,
        continuation: ExtendContinuation,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "extend_sheet_edges_with_continuation: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn untrim_outer(&self, face_index: usize) -> Result<Body> {
        self.solidcore_untrim_outer(face_index)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn untrim_outer(&self, face_index: usize) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "untrim_outer: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn trim_sheet_by_sheet(
        &self,
        sheet: &Body,
        points: &[DVec3],
    ) -> Result<Body> {
        self.solidcore_trim_sheet_by_sheet(sheet, points)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn trim_sheet_by_sheet(
        &self,
        sheet: &Body,
        points: &[DVec3],
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "trim_sheet_by_sheet: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn split_faces_by_sheet(
        &self,
        faces: &[usize],
        sheet: &Body,
    ) -> Result<Body> {
        self.solidcore_split_faces_by_sheet(faces, sheet)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn split_faces_by_sheet(
        &self,
        faces: &[usize],
        sheet: &Body,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "split_faces_by_sheet: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn shell_outward(
        &self,
        thickness: f64,
        open_face_indices: &[usize],
    ) -> Result<Body> {
        self.solidcore_shell_outward(thickness, open_face_indices)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn shell_outward(
        &self,
        thickness: f64,
        open_face_indices: &[usize],
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "shell_outward: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn scale_factors(
        &self,
        factors: [f64; 3],
        origin: DVec3,
    ) -> Result<Body> {
        self.solidcore_scale_factors(factors, origin)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn scale_factors(
        &self,
        factors: [f64; 3],
        origin: DVec3,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "scale_factors: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn fillet_variable(
        &self,
        edge_indices: &[usize],
        base_radius: f64,
        per_edge_samples: &[Option<Vec<(f64, f64)>>],
    ) -> Result<Body> {
        self.solidcore_fillet_variable(edge_indices, base_radius, per_edge_samples)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn fillet_variable(
        &self,
        edge_indices: &[usize],
        base_radius: f64,
        per_edge_samples: &[Option<Vec<(f64, f64)>>],
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "fillet_variable: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn step_text(&self) -> Result<String> {
        self.solidcore_step_text()
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn step_text(&self) -> Result<String> {
        Err(crate::GeometryError::BackendUnsupported(
            "step_text: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn curvature_samples(
        &self,
        grid: usize,
    ) -> Result<Vec<crate::solidcore::CurvatureSample>> {
        self.solidcore_curvature_samples(grid)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn curvature_samples(
        &self,
        grid: usize,
    ) -> Result<Vec<crate::solidcore::CurvatureSample>> {
        Err(crate::GeometryError::BackendUnsupported(
            "curvature_samples: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn face_curvature_grids(
        &self,
        grid: usize,
    ) -> Result<Vec<crate::solidcore::FaceCurvatureGrid>> {
        self.solidcore_face_curvature_grids(grid)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn face_curvature_grids(
        &self,
        grid: usize,
    ) -> Result<Vec<crate::solidcore::FaceCurvatureGrid>> {
        Err(crate::GeometryError::BackendUnsupported(
            "face_curvature_grids: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn outline_segments(
        &self,
        dir: glam::DVec3,
        up: glam::DVec3,
    ) -> Result<Vec<[glam::DVec2; 2]>> {
        self.solidcore_outline_segments(dir, up)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn outline_segments(
        &self,
        dir: glam::DVec3,
        up: glam::DVec3,
    ) -> Result<Vec<[glam::DVec2; 2]>> {
        Err(crate::GeometryError::BackendUnsupported(
            "outline_segments: the selected kernel does not carry this door".to_string(),
        ))
    }
}
