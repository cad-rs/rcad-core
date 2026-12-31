// Generated from the SolidCore method surface; the Thrivima-only build
// compiles the same API as unsupported stubs so downstream code keeps
// compiling while the 77 MB SolidCore engine stays out of the wasm.
#[cfg(not(feature = "kernel-solidcore"))]
impl Body {
pub fn solidcore_reduce_mesh(&self, target_triangles: usize) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_mesh_to_solid(&self, tolerance: f64) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_repair_mesh(&self) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_loft_to_point(profile: &[ProfileSegment], apex: DVec3) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_loft_to_point_tangent(
        profile: &[ProfileSegment],
        apex: DVec3,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_box(dx: f64, dy: f64, dz: f64) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_box_at(origin: DVec3, dx: f64, dy: f64, dz: f64) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_wedge(
        dx: f64,
        dy: f64,
        dz: f64,
        xmin: f64,
        zmin: f64,
        xmax: f64,
        zmax: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_wedge_at(
        origin: DVec3,
        dx: f64,
        dy: f64,
        dz: f64,
        xmin: f64,
        zmin: f64,
        xmax: f64,
        zmax: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_cylinder(origin: DVec3, radius: f64, height: f64) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_sphere(origin: DVec3, radius: f64) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_cone(origin: DVec3, radius_base: f64, radius_top: f64, height: f64) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_torus(origin: DVec3, radius_major: f64, radius_minor: f64) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_extrude(profile: &[ProfileSegment], direction: DVec3, depth: f64) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_revolve(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_extrude_walls(
        profile: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_revolve_open_profile_shell(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_revolve_shell(
        profile_verts: &[DVec3],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_revolve_profile(
        profile: &[ProfileSegment],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_revolve_profile_shell(
        profile: &[ProfileSegment],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_extrude_face_matches(
        &self,
        segments: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
        world_origin: DVec3,
    ) -> Result<(Vec<Option<usize>>, Option<usize>, Option<usize>)>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_face_surface(
        &self,
        index: usize,
    ) -> Result<Option<crate::geom_math::Surface3>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_sweep_along_path(
        profile: &[ProfileSegment],
        spine: &[ProfileSegment],
        cap_ends: bool,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_sweep_curve_3d(
        profile: &[ProfileSegment],
        spine_points: &[DVec3],
        cap_ends: bool,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_screw_sweep(
        profile: &[ProfileSegment],
        origin: DVec3,
        axis: DVec3,
        pitch: f64,
        turns: f64,
        tolerance: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_sweep_guided(
        profile: &[ProfileSegment],
        profile_normal: DVec3,
        spine: &[ProfileSegment],
        guide: &[ProfileSegment],
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_sweep_guided_shell(
        profile: &[ProfileSegment],
        profile_normal: DVec3,
        spine: &[ProfileSegment],
        guide: &[ProfileSegment],
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_extrude_draft(
        segments: &[ProfileSegment],
        direction: DVec3,
        depth: f64,
        draft_angle_deg: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_remove_faces(&self, indices: &[usize]) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_thicken_sheet(&self, thickness: f64) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_thicken_sheet_symmetric(&self, thickness: f64) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_offset_sheet_faces(
        &self,
        face_indices: &[usize],
        distance: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_knit_bodies(bodies: &[Body], tolerance: f64) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_extend_sheet_edges(
        &self,
        edge_indices: &[usize],
        distance: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_untrim_holes(&self, at: &[usize]) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_reverse_faces(&self) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_reverse_faces_selected(&self, face_indices: &[usize]) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_unstitch(&self) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_ruled_strip(
        &self,
        edge: usize,
        direction: glam::DVec3,
        distance: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_patch_profile(profile: &[crate::ProfileSegment]) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_patch_profiles(
        profiles: &[Vec<crate::ProfileSegment>],
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_boundary_patch(segments: &[crate::ProfileSegment]) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_surface_patch(
        surface: &crate::geom_math::Surface3,
        loops: &[Vec<DVec3>],
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_sew_shell(bodies: &[Body]) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_face_plane_normal(&self, index: usize) -> Result<Option<glam::DVec3>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_face_area_centroid(
        &self,
        face_index: usize,
    ) -> Result<Option<DVec3>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_draft_faces(
        &self,
        face_indices: &[usize],
        neutral_origin: [f64; 3],
        neutral_normal: [f64; 3],
        pull: [f64; 3],
        angle: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_move_faces(
        &self,
        face_indices: &[usize],
        distance: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_transform_face(
        &self,
        face_index: usize,
        translation: [f64; 3],
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        angle: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_face_line_segments(&self, index: usize) -> Result<Vec<[(f64, f64, f64); 2]>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_boundary_edge_polylines(
        &self,
        samples_per_edge: usize,
    ) -> Result<Vec<Vec<glam::DVec3>>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_from_mesh(
        positions: &[glam::DVec3],
        triangles: &[[u32; 3]],
        tolerance: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_boundary_edge_curves(
        &self,
        samples_per_edge: usize,
    ) -> Result<Vec<crate::dxf::BoundaryEdgeCurve>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_face_piece_key(&self, index: usize) -> Result<[i64; 3]>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_revolve_face_matches(
        &self,
        segments: &[ProfileSegment],
        axis_origin: DVec3,
        axis_dir: DVec3,
        angle_rad: f64,
        world_normal: DVec3,
    ) -> Result<(Vec<Option<usize>>, Option<usize>, Option<usize>)>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_loft(profiles: &[Vec<DVec3>], ruled: bool) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_loft_shell(profiles: &[Vec<DVec3>], ruled: bool) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_loft_with_handles(
        profiles: &[Vec<DVec3>],
        cap_ends: bool,
        ends: [LoftEndHandle; 2],
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_path(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_path_creased(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        creases: &[(DVec3, f64)],
        tolerance: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_path_control_moved(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        moves: &[(DVec3, DVec3)],
        tolerance: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_path_mirrored(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        plane_origin: DVec3,
        plane_normal: DVec3,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_cage_build(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        path: &[DVec3],
    ) -> Result<crate::solidcore::FormCage>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_cage_refine(
        cage: &crate::solidcore::FormCage,
    ) -> Result<crate::solidcore::FormCage>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_cage_insert_edge(
        cage: &crate::solidcore::FormCage,
        edge: (usize, usize),
    ) -> Result<crate::solidcore::FormCage>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_cage_insert_loop(
        cage: &crate::solidcore::FormCage,
        edge: (usize, usize),
        parallel_tolerance: f64,
    ) -> Result<crate::solidcore::FormCage>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_cage_insert_face_point(
        cage: &crate::solidcore::FormCage,
        face: usize,
    ) -> Result<crate::solidcore::FormCage>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_cage_set_vertex(
        cage: &mut crate::solidcore::FormCage,
        index: usize,
        position: DVec3,
    ) -> Result<()>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_cage_unweld(
        cage: &crate::solidcore::FormCage,
        index: usize,
    ) -> Result<crate::solidcore::FormCage>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_cage_transform(
        cage: &crate::solidcore::FormCage,
        translation: DVec3,
        axis: DVec3,
        angle_deg: f64,
        scale: f64,
    ) -> Result<crate::solidcore::FormCage>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_cage_pull(
        cage: &crate::solidcore::FormCage,
        face: usize,
        distance: f64,
    ) -> Result<crate::solidcore::FormCage>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_cage_project_plane(
        cage: &crate::solidcore::FormCage,
        origin: DVec3,
        normal: DVec3,
    ) -> Result<crate::solidcore::FormCage>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_cage_match(
        target: &crate::solidcore::FormCage,
        reference: &crate::solidcore::FormCage,
        mode: crate::solidcore::FormMatchMode,
    ) -> Result<crate::solidcore::FormCage>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_cage_blend(
        target: &crate::solidcore::FormCage,
        reference: &crate::solidcore::FormCage,
        t: f64,
    ) -> Result<crate::solidcore::FormCage>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_cage_repair(
        cage: &crate::solidcore::FormCage,
        tolerance: f64,
    ) -> crate::solidcore::FormCage
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub fn solidcore_form_cage_quality(
        cage: &crate::solidcore::FormCage,
    ) -> crate::solidcore::FormCageQuality
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub fn solidcore_form_cage_topology(
        cage: &crate::solidcore::FormCage,
    ) -> crate::solidcore::FormCageTopology
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub fn solidcore_form_from_cage(
        cage: &crate::solidcore::FormCage,
        levels: u32,
        creases: &[(usize, usize, f64)],
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_cage_report(
        cage: &crate::solidcore::FormCage,
        creases: &[(usize, usize, f64)],
    ) -> crate::solidcore::FormCageReport
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub fn solidcore_form_path_with_offset(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        offset: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_path_face_extrude(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        face: usize,
        distance: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_path_face_extrude_along(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        face: usize,
        distance: f64,
        direction: DVec3,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_path_symmetrize(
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
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_path_faces_extrude_along(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        faces: &[usize],
        distance: f64,
        direction: DVec3,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form_path_faces_extrude(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
        path: &[DVec3],
        faces: &[usize],
        distance: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_form(
        primitive: &str,
        width: f64,
        depth: f64,
        height: f64,
        levels: u32,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_morph_by_surface(
        &self,
        base_face: usize,
        control: &Body,
        control_face: usize,
        scale: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_morph_by_surface_with(
        &self,
        base_face: usize,
        control: &Body,
        control_face: usize,
        scale: f64,
        options: &MorphOptions,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_swept_volume_along(&self, path: &[SweptPathPiece]) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_foot_blend(
        &self,
        edge_index: usize,
        legs: [f64; 2],
        sagitta: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_weld_bead(
        &self,
        edges: &[usize],
        leg_a: f64,
        leg_b: f64,
        sagitta: f64,
        spans: &[[f64; 2]],
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_split_edges_at(&self, cuts: &[(usize, [f64; 3])]) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_join_edges_at(&self, vertices: &[usize]) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_weld_bead_meet(
        &self,
        face_a: usize,
        other: &Body,
        face_b: usize,
        leg_a: f64,
        leg_b: f64,
        sagitta: f64,
        spans: &[[f64; 2]],
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_edge_faces_along(
        &self,
        edge: usize,
        dir: [f64; 3],
    ) -> Result<[(usize, f64); 2]>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_edges_share_wedge(&self, edges: &[usize]) -> Result<bool>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_vertex_positions(&self) -> Result<Vec<[f64; 3]>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_open_edges(&self) -> Result<Vec<usize>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_delete_fillet_chain(&self, faces: &[usize]) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_points_in_wall(
        &self,
        faces: [usize; 2],
        thickness: f64,
        slack: f64,
        points: &[[f64; 3]],
    ) -> Result<bool>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_split_body_by_sheet(
        &self,
        sheet: &Body,
        sheet_face: usize,
    ) -> Result<Option<(Body, Body)>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_remove_faces_healing(&self, faces: &[usize]) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_remove_ring_groove(&self, faces: &[usize]) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_merge_faces(&self, keep_edges: &[usize]) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_move_face_net(
        &self,
        face_index: usize,
        picks: CvNetPicks,
        delta: [f64; 3],
        falloff: Option<(u32, CvFalloffShape)>,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_move_face_cvs_delta(
        &self,
        face_index: usize,
        moves: &[(usize, usize, [f64; 3])],
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_rebuild_surface_sheet(
        &self,
        deg_u: usize,
        deg_v: usize,
        spans_u: usize,
        spans_v: usize,
        tol: f64,
    ) -> Result<(Body, f64)>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_match_surface_plane(
        &self,
        edge: usize,
        plane_origin: DVec3,
        plane_normal: DVec3,
        order: SurfaceMatchOrder,
        rows: usize,
        blend: f64,
        held: SurfaceSeamBounds,
    ) -> Result<(Body, SurfaceSeamBounds)>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_match_surface_edge(
        &self,
        edge: usize,
        other: &Body,
        target_edge: usize,
        order: SurfaceMatchOrder,
        rows: usize,
        blend: f64,
        held: SurfaceSeamBounds,
    ) -> Result<(Body, SurfaceSeamBounds)>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_seam_continuity(
        &self,
        edges: &[usize],
        stations: usize,
        tolerances: SeamContinuityTolerances,
    ) -> Result<SeamContinuitySummary>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_face_surface_net(
        &self,
        face_index: usize,
        max_points: usize,
    ) -> Result<FaceSurfaceNetInfo>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_face_net_check(
        &self,
        face_index: usize,
        max_points: usize,
        tol: f64,
    ) -> Result<NetCheckSummary>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_wall_pairs(
        &self,
        faces: &[usize],
        min_thickness: f64,
        max_thickness: f64,
        max_draft_degrees: f64,
        slack: f64,
        tolerance: f64,
    ) -> Result<Vec<WallPairSummary>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_face_at(&self, point: [f64; 3], reach: f64) -> Result<Option<usize>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_faces_on_one_surface(
        &self,
        faces: &[usize],
        keep_edges: &[usize],
    ) -> Result<Vec<usize>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_face_box(&self, face_index: usize) -> Result<Option<([f64; 3], [f64; 3])>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_surface_probe(
        &self,
        face: usize,
        point: [f64; 3],
        tolerance: f64,
    ) -> Result<SurfaceProbeSummary>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_ray_hits(
        &self,
        origin: [f64; 3],
        direction: [f64; 3],
    ) -> Result<Vec<RayHitSummary>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_inner_corner_edges(&self) -> Result<Vec<InnerCornerEdge>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_tangent_edges(
        &self,
        edges: &[usize],
        angle_rad: f64,
    ) -> Result<TangentChainSummary>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_tangent_faces(
        &self,
        faces: &[usize],
        angle_rad: f64,
    ) -> Result<TangentChainSummary>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_stored_pick_check(
        &self,
        face: Option<usize>,
        edge: Option<usize>,
        point: [f64; 3],
    ) -> Result<StoredPickCheckSummary>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_edge_end(
        &self,
        point: [f64; 3],
        direction: [f64; 3],
        tolerance: f64,
    ) -> Result<EdgeEndSummary>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_facing_planes(
        &self,
        face_a: usize,
        face_b: usize,
    ) -> Result<Option<FacingPlanesSummary>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_drafted_planes(
        &self,
        face_a: usize,
        face_b: usize,
    ) -> Result<Option<DraftedPlanesSummary>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_edge_span_lengths(
        &self,
        edge: usize,
        spans: &[(f64, f64)],
    ) -> Result<Vec<f64>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_pick_at(&self, point: [f64; 3], tolerance: f64) -> Result<PickSummary>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_edge_comb(&self, edge: usize, teeth: usize) -> Result<Vec<EdgeCombTooth>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_face_net(&self, face_index: usize) -> Result<SurfaceNetSummary>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_face_net_points(&self, face_index: usize) -> Result<Vec<[f64; 3]>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_heal_tolerance_preview(&self) -> Result<HealToleranceSummary>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_heal_mode_preview(
        &self,
        mode: &str,
        max_gap: f64,
    ) -> Result<HealModePreview>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_check(&self, level: &str) -> Result<CheckSummary>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_fold_point(
        &self,
        face_index: usize,
        depth: f64,
        target: f64,
        flat: [f64; 2],
        at: f64,
    ) -> Result<[f64; 3]>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_develop_faces_sheet(
        &self,
        faces: &[usize],
        depth: f64,
        target: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_develop_faces(
        &self,
        faces: &[usize],
        depth: f64,
        target: f64,
    ) -> Result<Vec<DevelopFaceEntry>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_develop_face_sheet(
        &self,
        face_index: usize,
        depth: f64,
        target: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_develop_face(
        &self,
        face_index: usize,
        depth: f64,
        target: f64,
    ) -> Result<DevelopSummary>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_mirror_symmetric(&self, origin: DVec3, normal: DVec3) -> Result<bool>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_like_features(&self) -> Result<Vec<RoundFeatureGroup>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_heal(&self) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_heal_gaps(&self, max_gap: f64) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_heal_curve_cusps(&self) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_heal_periodic_seams(&self) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_swept_volume(&self, motion: &SweptMotion) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_mirrored(
        &self,
        plane_origin: DVec3,
        plane_normal: DVec3,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_fillet(&self, edge_indices: &[usize], radius: f64) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_chamfer(&self, edge_indices: &[usize], distance: f64) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_chamfer_asymmetric(
        &self,
        edge_indices: &[usize],
        face_index: usize,
        distance: f64,
        distance2: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_chamfer_distance_angle(
        &self,
        edge_indices: &[usize],
        face_index: usize,
        distance: f64,
        angle: f64,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_shell(
        &self,
        thickness: f64,
        open_face_indices: &[usize],
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_fillet_sheets(
        &self,
        other: &Body,
        section: SheetFilletSection,
        trim: bool,
        tolerance: f64,
        stations: usize,
        seam: SeamContinuityTolerances,
    ) -> Result<(Body, Option<(Body, Body)>)>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_blend_sheet_edges(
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
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_fillet_crossing(
        &self,
        other: &Body,
        sides: [SheetSide; 2],
        section: SheetFilletSection,
        trim: bool,
        tolerance: f64,
        stations: usize,
        seam: SeamContinuityTolerances,
    ) -> Result<(Body, Option<(Body, Body)>)>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_extend_sheet_edges_with_continuation(
        &self,
        edge_indices: &[usize],
        distance: f64,
        continuation: ExtendContinuation,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_untrim_outer(&self, face_index: usize) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_trim_sheet_by_sheet(
        &self,
        sheet: &Body,
        points: &[DVec3],
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_split_faces_by_sheet(
        &self,
        faces: &[usize],
        sheet: &Body,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_shell_outward(
        &self,
        thickness: f64,
        open_face_indices: &[usize],
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_scale_factors(
        &self,
        factors: [f64; 3],
        origin: DVec3,
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_fillet_variable(
        &self,
        edge_indices: &[usize],
        base_radius: f64,
        per_edge_samples: &[Option<Vec<(f64, f64)>>],
    ) -> Result<Body>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_face_plane(&self, index: usize) -> Option<(DVec3, DVec3)>
    {
        unimplemented!("the SolidCore kernel is not compiled in this build")
    }

pub fn solidcore_step_text(&self) -> Result<String>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_curvature_samples(
        &self,
        grid: usize,
    ) -> Result<Vec<crate::solidcore::CurvatureSample>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_face_curvature_grids(
        &self,
        grid: usize,
    ) -> Result<Vec<crate::solidcore::FaceCurvatureGrid>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

pub fn solidcore_outline_segments(
        &self,
        dir: glam::DVec3,
        up: glam::DVec3,
    ) -> Result<Vec<[glam::DVec2; 2]>>
    {
        Err(crate::GeometryError::BackendUnsupported(
            "the SolidCore kernel is not compiled in this build".to_string(),
        ))
    }

}