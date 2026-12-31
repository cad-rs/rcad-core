// Kernel-neutral method names for the old `solidcore_*` surface.
// The real engines stay behind the feature; these wrappers are the
// public API so downstream never names a kernel.
impl Body {
    #[cfg(feature = "kernel-solidcore")]
    pub fn reduce_mesh(&self, target_triangles: usize) -> Result<Body> {
        self.solidcore_reduce_mesh(target_triangles)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn reduce_mesh(&self, target_triangles: usize) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "reduce_mesh: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn mesh_to_solid(&self, tolerance: f64) -> Result<Body> {
        self.solidcore_mesh_to_solid(tolerance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn mesh_to_solid(&self, tolerance: f64) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "mesh_to_solid: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn repair_mesh(&self) -> Result<Body> {
        self.solidcore_repair_mesh()
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn repair_mesh(&self) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "repair_mesh: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn loft_to_point_tangent(
        profile: &[ProfileSegment],
        apex: DVec3,
    ) -> Result<Body> {
        Body::solidcore_loft_to_point_tangent(profile, apex)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn loft_to_point_tangent(
        profile: &[ProfileSegment],
        apex: DVec3,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "loft_to_point_tangent: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn box_at(origin: DVec3, dx: f64, dy: f64, dz: f64) -> Result<Body> {
        Body::solidcore_box_at(origin, dx, dy, dz)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn box_at(origin: DVec3, dx: f64, dy: f64, dz: f64) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "box_at: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn extrude(profile: &[ProfileSegment], direction: DVec3, depth: f64) -> Result<Body> {
        Body::solidcore_extrude(profile, direction, depth)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn extrude(profile: &[ProfileSegment], direction: DVec3, depth: f64) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "extrude: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn revolve(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        Body::solidcore_revolve(profile_verts, axis_origin, axis_dir, angle_rad)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn revolve(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "revolve: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn extrude_walls(
        profile: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
    ) -> Result<Body> {
        Body::solidcore_extrude_walls(profile, direction, depth)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn extrude_walls(
        profile: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "extrude_walls: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn revolve_open_profile_shell(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        Body::solidcore_revolve_open_profile_shell(profile_verts, axis_origin, axis_dir, angle_rad)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn revolve_open_profile_shell(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "revolve_open_profile_shell: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn revolve_shell(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        Body::solidcore_revolve_shell(profile_verts, axis_origin, axis_dir, angle_rad)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn revolve_shell(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "revolve_shell: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn revolve_profile_shell(
        profile: &[ProfileSegment],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        Body::solidcore_revolve_profile_shell(profile, axis_origin, axis_dir, angle_rad)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn revolve_profile_shell(
        profile: &[ProfileSegment],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "revolve_profile_shell: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn extrude_face_matches(
        &self,
        segments: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
        world_origin: DVec3,
    ) -> Result<(Vec<Option<usize>>, Option<usize>, Option<usize>)> {
        self.solidcore_extrude_face_matches(segments, direction, depth, world_origin)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn extrude_face_matches(
        &self,
        segments: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
        world_origin: DVec3,
    ) -> Result<(Vec<Option<usize>>, Option<usize>, Option<usize>)> {
        Err(crate::GeometryError::BackendUnsupported(
            "extrude_face_matches: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn face_surface(
        &self,
        index: usize,
    ) -> Result<Option<crate::geom_math::Surface3>> {
        self.solidcore_face_surface(index)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn face_surface(
        &self,
        index: usize,
    ) -> Result<Option<crate::geom_math::Surface3>> {
        Err(crate::GeometryError::BackendUnsupported(
            "face_surface: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn sweep_along_path(
        profile: &[ProfileSegment],
        spine: &[ProfileSegment],
        cap_ends: bool,
    ) -> Result<Body> {
        Body::solidcore_sweep_along_path(profile, spine, cap_ends)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn sweep_along_path(
        profile: &[ProfileSegment],
        spine: &[ProfileSegment],
        cap_ends: bool,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "sweep_along_path: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn sweep_curve_3d(
        profile: &[ProfileSegment],
        spine_points: &[DVec3],
        cap_ends: bool,
    ) -> Result<Body> {
        Body::solidcore_sweep_curve_3d(profile, spine_points, cap_ends)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn sweep_curve_3d(
        profile: &[ProfileSegment],
        spine_points: &[DVec3],
        cap_ends: bool,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "sweep_curve_3d: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn screw_sweep(
        profile: &[ProfileSegment],
        origin: DVec3,
        axis: DVec3,
        pitch: f64,
        turns: f64,
        tolerance: f64,
    ) -> Result<Body> {
        Body::solidcore_screw_sweep(profile, origin, axis, pitch, turns, tolerance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn screw_sweep(
        profile: &[ProfileSegment],
        origin: DVec3,
        axis: DVec3,
        pitch: f64,
        turns: f64,
        tolerance: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "screw_sweep: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn sweep_guided(
        profile: &[ProfileSegment],
        profile_normal: DVec3,
        spine: &[ProfileSegment],
        guide: &[ProfileSegment],
    ) -> Result<Body> {
        Body::solidcore_sweep_guided(profile, profile_normal, spine, guide)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn sweep_guided(
        profile: &[ProfileSegment],
        profile_normal: DVec3,
        spine: &[ProfileSegment],
        guide: &[ProfileSegment],
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "sweep_guided: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn sweep_guided_shell(
        profile: &[ProfileSegment],
        profile_normal: DVec3,
        spine: &[ProfileSegment],
        guide: &[ProfileSegment],
    ) -> Result<Body> {
        Body::solidcore_sweep_guided_shell(profile, profile_normal, spine, guide)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn sweep_guided_shell(
        profile: &[ProfileSegment],
        profile_normal: DVec3,
        spine: &[ProfileSegment],
        guide: &[ProfileSegment],
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "sweep_guided_shell: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn extrude_draft(
        segments: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
        draft_angle_deg: f64,
    ) -> Result<Body> {
        Body::solidcore_extrude_draft(segments, direction, depth, draft_angle_deg)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn extrude_draft(
        segments: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
        draft_angle_deg: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "extrude_draft: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn remove_faces(&self, indices: &[usize]) -> Result<Body> {
        self.solidcore_remove_faces(indices)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn remove_faces(&self, indices: &[usize]) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "remove_faces: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn thicken_sheet(&self, thickness: f64) -> Result<Body> {
        self.solidcore_thicken_sheet(thickness)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn thicken_sheet(&self, thickness: f64) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "thicken_sheet: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn thicken_sheet_symmetric(&self, thickness: f64) -> Result<Body> {
        self.solidcore_thicken_sheet_symmetric(thickness)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn thicken_sheet_symmetric(&self, thickness: f64) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "thicken_sheet_symmetric: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn offset_sheet_faces(
        &self,
        face_indices: &[usize],
        distance: f64,
    ) -> Result<Body> {
        self.solidcore_offset_sheet_faces(face_indices, distance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn offset_sheet_faces(
        &self,
        face_indices: &[usize],
        distance: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "offset_sheet_faces: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn knit_bodies(bodies: &[Body], tolerance: f64) -> Result<Body> {
        Body::solidcore_knit_bodies(bodies, tolerance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn knit_bodies(bodies: &[Body], tolerance: f64) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "knit_bodies: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn extend_sheet_edges(
        &self,
        edge_indices: &[usize],
        distance: f64,
    ) -> Result<Body> {
        self.solidcore_extend_sheet_edges(edge_indices, distance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn extend_sheet_edges(
        &self,
        edge_indices: &[usize],
        distance: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "extend_sheet_edges: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn surface_patch(
        surface: &crate::geom_math::Surface3,
        loops: &[Vec<DVec3>],
    ) -> Result<Body> {
        Body::solidcore_surface_patch(surface, loops)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn surface_patch(
        surface: &crate::geom_math::Surface3,
        loops: &[Vec<DVec3>],
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "surface_patch: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn sew_shell(bodies: &[Body]) -> Result<Body> {
        Body::solidcore_sew_shell(bodies)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn sew_shell(bodies: &[Body]) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "sew_shell: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn face_plane_normal(&self, index: usize) -> Result<Option<glam::DVec3>> {
        self.solidcore_face_plane_normal(index)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn face_plane_normal(&self, index: usize) -> Result<Option<glam::DVec3>> {
        Err(crate::GeometryError::BackendUnsupported(
            "face_plane_normal: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn draft_faces(
        &self,
        face_indices: &[usize],
        neutral_origin: [f64; 3],
        neutral_normal: [f64; 3],
        pull: [f64; 3],
        angle: f64,
    ) -> Result<Body> {
        self.solidcore_draft_faces(face_indices, neutral_origin, neutral_normal, pull, angle)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn draft_faces(
        &self,
        face_indices: &[usize],
        neutral_origin: [f64; 3],
        neutral_normal: [f64; 3],
        pull: [f64; 3],
        angle: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "draft_faces: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn move_faces(
        &self,
        face_indices: &[usize],
        distance: f64,
    ) -> Result<Body> {
        self.solidcore_move_faces(face_indices, distance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn move_faces(
        &self,
        face_indices: &[usize],
        distance: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "move_faces: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn boundary_edge_polylines(
        &self,
        samples_per_edge: usize,
    ) -> Result<Vec<Vec<glam::DVec3>>> {
        self.solidcore_boundary_edge_polylines(samples_per_edge)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn boundary_edge_polylines(
        &self,
        samples_per_edge: usize,
    ) -> Result<Vec<Vec<glam::DVec3>>> {
        Err(crate::GeometryError::BackendUnsupported(
            "boundary_edge_polylines: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn from_mesh(
        positions: &[glam::DVec3],
        triangles: &[[u32; 3]],
        tolerance: f64,
    ) -> Result<Body> {
        Body::solidcore_from_mesh(positions, triangles, tolerance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn from_mesh(
        positions: &[glam::DVec3],
        triangles: &[[u32; 3]],
        tolerance: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "from_mesh: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn boundary_edge_curves(
        &self,
        samples_per_edge: usize,
    ) -> Result<Vec<crate::dxf::BoundaryEdgeCurve>> {
        self.solidcore_boundary_edge_curves(samples_per_edge)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn boundary_edge_curves(
        &self,
        samples_per_edge: usize,
    ) -> Result<Vec<crate::dxf::BoundaryEdgeCurve>> {
        Err(crate::GeometryError::BackendUnsupported(
            "boundary_edge_curves: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn revolve_face_matches(
        &self,
        segments: &[ProfileSegment],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
        world_normal: DVec3,
    ) -> Result<(Vec<Option<usize>>, Option<usize>, Option<usize>)> {
        self.solidcore_revolve_face_matches(segments, axis_origin, axis_dir, angle_rad, world_normal)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn revolve_face_matches(
        &self,
        segments: &[ProfileSegment],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
        world_normal: DVec3,
    ) -> Result<(Vec<Option<usize>>, Option<usize>, Option<usize>)> {
        Err(crate::GeometryError::BackendUnsupported(
            "revolve_face_matches: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn loft_shell(profiles: &[Vec<DVec3>], ruled: bool) -> Result<Body> {
        Body::solidcore_loft_shell(profiles, ruled)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn loft_shell(profiles: &[Vec<DVec3>], ruled: bool) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "loft_shell: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn loft_with_handles(
        profiles: &[Vec<DVec3>],
        cap_ends: bool,
        ends: [LoftEndHandle; 2],
    ) -> Result<Body> {
        Body::solidcore_loft_with_handles(profiles, cap_ends, ends)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn loft_with_handles(
        profiles: &[Vec<DVec3>],
        cap_ends: bool,
        ends: [LoftEndHandle; 2],
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "loft_with_handles: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_path(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
    ) -> Result<Body> {
        Body::solidcore_form_path(primitive, width, depth, height, levels, path)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_path(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_path: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_path_creased(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        creases: &[(DVec3, f64)],
        tolerance: f64,
    ) -> Result<Body> {
        Body::solidcore_form_path_creased(primitive, width, depth, height, levels, path, creases, tolerance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_path_creased(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        creases: &[(DVec3, f64)],
        tolerance: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_path_creased: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_path_control_moved(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        moves: &[(DVec3, DVec3)],
        tolerance: f64,
    ) -> Result<Body> {
        Body::solidcore_form_path_control_moved(primitive, width, depth, height, levels, path, moves, tolerance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_path_control_moved(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        moves: &[(DVec3, DVec3)],
        tolerance: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_path_control_moved: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_path_mirrored(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        plane_origin: DVec3,
        plane_normal: DVec3,
    ) -> Result<Body> {
        Body::solidcore_form_path_mirrored(primitive, width, depth, height, levels, path, plane_origin, plane_normal)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_path_mirrored(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        plane_origin: DVec3,
        plane_normal: DVec3,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_path_mirrored: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_build(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        path: &[DVec3],
    ) -> Result<crate::solidcore::FormCage> {
        Body::solidcore_form_cage_build(primitive, width, depth, height, path)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_build(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        path: &[DVec3],
    ) -> Result<crate::solidcore::FormCage> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_cage_build: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_refine(
        cage: &crate::solidcore::FormCage,
    ) -> Result<crate::solidcore::FormCage> {
        Body::solidcore_form_cage_refine(cage)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_refine(
        cage: &crate::solidcore::FormCage,
    ) -> Result<crate::solidcore::FormCage> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_cage_refine: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_insert_edge(
        cage: &crate::solidcore::FormCage,
        edge: (usize, usize),
    ) -> Result<crate::solidcore::FormCage> {
        Body::solidcore_form_cage_insert_edge(cage, edge)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_insert_edge(
        cage: &crate::solidcore::FormCage,
        edge: (usize, usize),
    ) -> Result<crate::solidcore::FormCage> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_cage_insert_edge: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_insert_loop(
        cage: &crate::solidcore::FormCage,
        edge: (usize, usize),
        parallel_tolerance: f64,
    ) -> Result<crate::solidcore::FormCage> {
        Body::solidcore_form_cage_insert_loop(cage, edge, parallel_tolerance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_insert_loop(
        cage: &crate::solidcore::FormCage,
        edge: (usize, usize),
        parallel_tolerance: f64,
    ) -> Result<crate::solidcore::FormCage> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_cage_insert_loop: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_insert_face_point(
        cage: &crate::solidcore::FormCage,
        face: usize,
    ) -> Result<crate::solidcore::FormCage> {
        Body::solidcore_form_cage_insert_face_point(cage, face)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_insert_face_point(
        cage: &crate::solidcore::FormCage,
        face: usize,
    ) -> Result<crate::solidcore::FormCage> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_cage_insert_face_point: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_set_vertex(
        cage: &mut crate::solidcore::FormCage,
        index: usize,
        position: DVec3,
    ) -> Result<()> {
        Body::solidcore_form_cage_set_vertex(cage, index, position)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_set_vertex(
        cage: &mut crate::solidcore::FormCage,
        index: usize,
        position: DVec3,
    ) -> Result<()> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_cage_set_vertex: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_unweld(
        cage: &crate::solidcore::FormCage,
        index: usize,
    ) -> Result<crate::solidcore::FormCage> {
        Body::solidcore_form_cage_unweld(cage, index)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_unweld(
        cage: &crate::solidcore::FormCage,
        index: usize,
    ) -> Result<crate::solidcore::FormCage> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_cage_unweld: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_transform(
        cage: &crate::solidcore::FormCage,
        translation: DVec3,
        axis: DVec3,
        angle_deg: f64,
        scale: f64,
    ) -> Result<crate::solidcore::FormCage> {
        Body::solidcore_form_cage_transform(cage, translation, axis, angle_deg, scale)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_transform(
        cage: &crate::solidcore::FormCage,
        translation: DVec3,
        axis: DVec3,
        angle_deg: f64,
        scale: f64,
    ) -> Result<crate::solidcore::FormCage> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_cage_transform: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_pull(
        cage: &crate::solidcore::FormCage,
        face: usize,
        distance: f64,
    ) -> Result<crate::solidcore::FormCage> {
        Body::solidcore_form_cage_pull(cage, face, distance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_pull(
        cage: &crate::solidcore::FormCage,
        face: usize,
        distance: f64,
    ) -> Result<crate::solidcore::FormCage> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_cage_pull: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_project_plane(
        cage: &crate::solidcore::FormCage,
        origin: DVec3,
        normal: DVec3,
    ) -> Result<crate::solidcore::FormCage> {
        Body::solidcore_form_cage_project_plane(cage, origin, normal)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_project_plane(
        cage: &crate::solidcore::FormCage,
        origin: DVec3,
        normal: DVec3,
    ) -> Result<crate::solidcore::FormCage> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_cage_project_plane: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_match(
        target: &crate::solidcore::FormCage,
        reference: &crate::solidcore::FormCage,
        mode: crate::solidcore::FormMatchMode,
    ) -> Result<crate::solidcore::FormCage> {
        Body::solidcore_form_cage_match(target, reference, mode)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_match(
        target: &crate::solidcore::FormCage,
        reference: &crate::solidcore::FormCage,
        mode: crate::solidcore::FormMatchMode,
    ) -> Result<crate::solidcore::FormCage> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_cage_match: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_blend(
        target: &crate::solidcore::FormCage,
        reference: &crate::solidcore::FormCage,
        t: f64,
    ) -> Result<crate::solidcore::FormCage> {
        Body::solidcore_form_cage_blend(target, reference, t)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_blend(
        target: &crate::solidcore::FormCage,
        reference: &crate::solidcore::FormCage,
        t: f64,
    ) -> Result<crate::solidcore::FormCage> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_cage_blend: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_repair(
        cage: &crate::solidcore::FormCage,
        tolerance: f64,
    ) -> crate::solidcore::FormCage {
        Body::solidcore_form_cage_repair(cage, tolerance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_repair(
        cage: &crate::solidcore::FormCage,
        tolerance: f64,
    ) -> crate::solidcore::FormCage {
        unimplemented!("form_cage_repair: the SolidCore kernel is not compiled in this build")
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_quality(
        cage: &crate::solidcore::FormCage,
    ) -> crate::solidcore::FormCageQuality {
        Body::solidcore_form_cage_quality(cage)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_quality(
        cage: &crate::solidcore::FormCage,
    ) -> crate::solidcore::FormCageQuality {
        unimplemented!("form_cage_quality: the SolidCore kernel is not compiled in this build")
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_topology(
        cage: &crate::solidcore::FormCage,
    ) -> crate::solidcore::FormCageTopology {
        Body::solidcore_form_cage_topology(cage)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_topology(
        cage: &crate::solidcore::FormCage,
    ) -> crate::solidcore::FormCageTopology {
        unimplemented!("form_cage_topology: the SolidCore kernel is not compiled in this build")
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_from_cage(
        cage: &crate::solidcore::FormCage,
        levels: u32,
        creases: &[(usize, usize, f64)],
    ) -> Result<Body> {
        Body::solidcore_form_from_cage(cage, levels, creases)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_from_cage(
        cage: &crate::solidcore::FormCage,
        levels: u32,
        creases: &[(usize, usize, f64)],
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_from_cage: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_cage_report(
        cage: &crate::solidcore::FormCage,
        creases: &[(usize, usize, f64)],
    ) -> crate::solidcore::FormCageReport {
        Body::solidcore_form_cage_report(cage, creases)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_cage_report(
        cage: &crate::solidcore::FormCage,
        creases: &[(usize, usize, f64)],
    ) -> crate::solidcore::FormCageReport {
        unimplemented!("form_cage_report: the SolidCore kernel is not compiled in this build")
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_path_with_offset(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        offset: f64,
    ) -> Result<Body> {
        Body::solidcore_form_path_with_offset(primitive, width, depth, height, levels, path, offset)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_path_with_offset(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        offset: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_path_with_offset: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_path_face_extrude(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        face: usize,
        distance: f64,
    ) -> Result<Body> {
        Body::solidcore_form_path_face_extrude(primitive, width, depth, height, levels, path, face, distance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_path_face_extrude(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        face: usize,
        distance: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_path_face_extrude: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_path_face_extrude_along(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        face: usize,
        distance: f64,
        direction: DVec3,
    ) -> Result<Body> {
        Body::solidcore_form_path_face_extrude_along(primitive, width, depth, height, levels, path, face, distance, direction)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_path_face_extrude_along(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        face: usize,
        distance: f64,
        direction: DVec3,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_path_face_extrude_along: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_path_symmetrize(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        plane_origin: DVec3,
        plane_normal: DVec3,
        keep: FormMirrorKeep,
        tolerance: f64,
    ) -> Result<Body> {
        Body::solidcore_form_path_symmetrize(primitive, width, depth, height, levels, path, plane_origin, plane_normal, keep, tolerance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_path_symmetrize(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        plane_origin: DVec3,
        plane_normal: DVec3,
        keep: FormMirrorKeep,
        tolerance: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_path_symmetrize: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_path_faces_extrude_along(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        faces: &[usize],
        distance: f64,
        direction: DVec3,
    ) -> Result<Body> {
        Body::solidcore_form_path_faces_extrude_along(primitive, width, depth, height, levels, path, faces, distance, direction)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_path_faces_extrude_along(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        faces: &[usize],
        distance: f64,
        direction: DVec3,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_path_faces_extrude_along: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form_path_faces_extrude(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        faces: &[usize],
        distance: f64,
    ) -> Result<Body> {
        Body::solidcore_form_path_faces_extrude(primitive, width, depth, height, levels, path, faces, distance)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form_path_faces_extrude(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        faces: &[usize],
        distance: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "form_path_faces_extrude: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn form(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
    ) -> Result<Body> {
        Body::solidcore_form(primitive, width, depth, height, levels)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn form(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "form: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn morph_by_surface(
        &self,
        base_face: usize,
        control: &Body,
        control_face: usize,
        scale: f64,
    ) -> Result<Body> {
        self.solidcore_morph_by_surface(base_face, control, control_face, scale)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn morph_by_surface(
        &self,
        base_face: usize,
        control: &Body,
        control_face: usize,
        scale: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "morph_by_surface: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn morph_by_surface_with(
        &self,
        base_face: usize,
        control: &Body,
        control_face: usize,
        scale: f64,
        options: &MorphOptions,
    ) -> Result<Body> {
        self.solidcore_morph_by_surface_with(base_face, control, control_face, scale, options)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn morph_by_surface_with(
        &self,
        base_face: usize,
        control: &Body,
        control_face: usize,
        scale: f64,
        options: &MorphOptions,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "morph_by_surface_with: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn swept_volume_along(&self, path: &[SweptPathPiece]) -> Result<Body> {
        self.solidcore_swept_volume_along(path)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn swept_volume_along(&self, path: &[SweptPathPiece]) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "swept_volume_along: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn foot_blend(
        &self,
        edge_index: usize,
        legs: [f64; 2],
        sagitta: f64,
    ) -> Result<Body> {
        self.solidcore_foot_blend(edge_index, legs, sagitta)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn foot_blend(
        &self,
        edge_index: usize,
        legs: [f64; 2],
        sagitta: f64,
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "foot_blend: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn weld_bead(
        &self,
        edges: &[usize],
        leg_a: f64,
        leg_b: f64,
        sagitta: f64,
        spans: &[[f64; 2]],
    ) -> Result<Body> {
        self.solidcore_weld_bead(edges, leg_a, leg_b, sagitta, spans)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn weld_bead(
        &self,
        edges: &[usize],
        leg_a: f64,
        leg_b: f64,
        sagitta: f64,
        spans: &[[f64; 2]],
    ) -> Result<Body> {
        Err(crate::GeometryError::BackendUnsupported(
            "weld_bead: the selected kernel does not carry this door".to_string(),
        ))
    }
    #[cfg(feature = "kernel-solidcore")]
    pub fn split_edges_at(&self, cuts: &[(usize, [f64; 3])]) -> Result<Body> {
        if self.is_occt_rust() {
            return crate::thrivima_surface::split_edges_at(self, cuts);
        }
        self.solidcore_split_edges_at(cuts)
    }
    #[cfg(not(feature = "kernel-solidcore"))]
    pub fn split_edges_at(&self, cuts: &[(usize, [f64; 3])]) -> Result<Body> {
        if self.is_occt_rust() {
            return crate::thrivima_surface::split_edges_at(self, cuts);
        }
        Err(crate::GeometryError::BackendUnsupported(
            "split_edges_at: the selected kernel does not carry this door".to_string(),
        ))
    }
}
