//! Kernel capability table: what the selected kernel can actually do.
//!
//! The core keeps one kernel per build (`kernel-thrivima` by default,
//! `kernel-solidcore` opt-in). The workbenches use this table to hide
//! SolidCore-only commands instead of dispatching on a kernel name.

/// SolidCore-only inspection/report commands. These read the kernel's
/// control nets, continuity data, wall pairs, curvature combs or healing
/// diagnostics, none of which the Thrivima backend carries. The ids are
/// exact (the `_apply` variants are their own commands); keeping the list
/// explicit avoids hiding neutral `inspect_*` tools by accident.
const SOLIDCORE_INSPECTIONS: &[&str] = &[
    "rcad.part.inspect_check",
    "rcad.part.inspect_check_apply",
    "rcad.part.inspect_continuity",
    "rcad.part.inspect_continuity_apply",
    "rcad.part.inspect_control_net",
    "rcad.part.inspect_control_net_apply",
    "rcad.part.inspect_control_net_check",
    "rcad.part.inspect_control_net_check_apply",
    "rcad.part.inspect_develop",
    "rcad.part.inspect_develop_apply",
    "rcad.part.inspect_develop_faces",
    "rcad.part.inspect_develop_faces_apply",
    "rcad.part.inspect_drafted_planes",
    "rcad.part.inspect_drafted_planes_apply",
    "rcad.part.inspect_edge_comb",
    "rcad.part.inspect_edge_comb_apply",
    "rcad.part.inspect_edge_end",
    "rcad.part.inspect_edge_end_apply",
    "rcad.part.inspect_edge_faces_along",
    "rcad.part.inspect_edge_faces_along_apply",
    "rcad.part.inspect_face_box",
    "rcad.part.inspect_face_box_apply",
    "rcad.part.inspect_face_net",
    "rcad.part.inspect_face_net_apply",
    "rcad.part.inspect_facing_planes",
    "rcad.part.inspect_facing_planes_apply",
    "rcad.part.inspect_fold_point",
    "rcad.part.inspect_fold_point_apply",
    "rcad.part.inspect_heal_mode_preview",
    "rcad.part.inspect_heal_mode_preview_apply",
    "rcad.part.inspect_heal_preview",
    "rcad.part.inspect_inner_corners",
    "rcad.part.inspect_like_features",
    "rcad.part.inspect_mirror_symmetry",
    "rcad.part.inspect_mirror_symmetry_apply",
    "rcad.part.inspect_open_edges",
    "rcad.part.inspect_pick",
    "rcad.part.inspect_pick_apply",
    "rcad.part.inspect_ray_cast",
    "rcad.part.inspect_ray_cast_apply",
    "rcad.part.inspect_same_surface",
    "rcad.part.inspect_same_surface_apply",
    "rcad.part.inspect_share_wedge",
    "rcad.part.inspect_share_wedge_apply",
    "rcad.part.inspect_span_lengths",
    "rcad.part.inspect_span_lengths_apply",
    "rcad.part.inspect_stored_pick",
    "rcad.part.inspect_stored_pick_apply",
    "rcad.part.inspect_surface_net",
    "rcad.part.inspect_surface_net_apply",
    "rcad.part.inspect_surface_probe",
    "rcad.part.inspect_surface_probe_apply",
    "rcad.part.inspect_tangent_edges",
    "rcad.part.inspect_tangent_edges_apply",
    "rcad.part.inspect_tangent_faces",
    "rcad.part.inspect_tangent_faces_apply",
    "rcad.part.inspect_wall_holds",
    "rcad.part.inspect_wall_holds_apply",
    "rcad.part.inspect_wall_pairs",
    "rcad.part.inspect_wall_pairs_apply",
];

/// The capability flags of the selected kernel.
#[derive(Clone, Copy, Debug)]
pub struct KernelCapabilities {
    /// Control-cage form / subdivision tools.
    pub form: bool,
    /// Surface deform / control-point-net tools.
    pub deform: bool,
    /// Healing (gaps, cusps, periodic seams).
    pub heal: bool,
    /// Surface develop / unroll.
    pub develop: bool,
    /// Weld bead / foot blend (the SolidCore weld tools; the weldment
    /// frame commands are neutral and stay visible).
    pub weld: bool,
    /// Mesh to solid / reduce / repair.
    pub mesh_fit: bool,
    /// Delete fillet chain.
    pub delete_fillet: bool,
    /// Remove ring groove.
    pub remove_ring_groove: bool,
    /// Remove faces with healing.
    pub remove_faces_healing: bool,
    /// SolidCore-only inspection/report tools (control nets, continuity,
    /// wall pairs, curvature combs, healing diagnostics, …).
    pub solidcore_inspect: bool,
}

impl KernelCapabilities {
    /// Every capability (the SolidCore parity build).
    pub const fn all_supported() -> Self {
        Self {
            form: true,
            deform: true,
            heal: true,
            develop: true,
            weld: true,
            mesh_fit: true,
            delete_fillet: true,
            remove_ring_groove: true,
            remove_faces_healing: true,
            solidcore_inspect: true,
        }
    }

    /// No SolidCore-only capability (the default Thrivima web/desktop build).
    pub const fn none() -> Self {
        Self {
            form: false,
            deform: false,
            heal: false,
            develop: false,
            weld: false,
            mesh_fit: false,
            delete_fillet: false,
            remove_ring_groove: false,
            remove_faces_healing: false,
            solidcore_inspect: false,
        }
    }

    /// Whether the whole table is enabled (no filtering needed).
    pub const fn all(&self) -> bool {
        self.form
            && self.deform
            && self.heal
            && self.develop
            && self.weld
            && self.mesh_fit
            && self.delete_fillet
            && self.remove_ring_groove
            && self.remove_faces_healing
            && self.solidcore_inspect
    }

    /// Whether a command id is available on this kernel.
    pub fn supports_command(&self, id: &str) -> bool {
        if id.starts_with("rcad.part.form") {
            self.form
        } else if id.starts_with("rcad.part.deform")
            || id.starts_with("rcad.part.morph")
            || id.starts_with("rcad.part.move_cv")
        {
            self.deform
        } else if id.starts_with("rcad.part.heal") {
            self.heal
        } else if id.starts_with("rcad.part.develop") {
            self.develop
        } else if id.starts_with("rcad.part.weld_bead")
            || id.starts_with("rcad.part.foot_blend")
        {
            self.weld
        } else if id.starts_with("rcad.part.mesh_to_solid")
            || id.starts_with("rcad.part.mesh_reduce")
            || id.starts_with("rcad.part.mesh_repair")
        {
            self.mesh_fit
        } else if id.starts_with("rcad.part.delete_fillet") {
            self.delete_fillet
        } else if id.starts_with("rcad.part.remove_ring_groove") {
            self.remove_ring_groove
        } else if id.starts_with("rcad.part.remove_faces_healing") {
            self.remove_faces_healing
        } else if SOLIDCORE_INSPECTIONS.contains(&id) {
            self.solidcore_inspect
        } else {
            true
        }
    }
}

#[cfg(feature = "kernel-solidcore")]
pub const CAPABILITIES: KernelCapabilities = KernelCapabilities::all_supported();

#[cfg(not(feature = "kernel-solidcore"))]
pub const CAPABILITIES: KernelCapabilities = KernelCapabilities::none();

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_default_build_hides_solidcore_only_commands() {
        let caps = KernelCapabilities::none();
        for id in [
            "rcad.part.form",
            "rcad.part.form_cage_create",
            "rcad.part.move_cv_net",
            "rcad.part.heal_gaps",
            "rcad.part.develop_faces",
            "rcad.part.weld_bead",
            "rcad.part.mesh_to_solid",
            "rcad.part.delete_fillet",
            "rcad.part.remove_ring_groove",
            "rcad.part.remove_faces_healing",
            "rcad.part.inspect_wall_pairs",
            "rcad.part.inspect_continuity_apply",
        ] {
            assert!(!caps.supports_command(id), "{id} should be hidden");
        }
        for id in [
            "rcad.part.box",
            "rcad.part.fillet",
            "rcad.part.weld_add",
            "rcad.part.weld_remove",
            "rcad.part.inspect_analysis",
            "rcad.part.inspect_symmetry",
            "rcad.part.mass_properties",
        ] {
            assert!(caps.supports_command(id), "{id} should stay visible");
        }
    }

    #[test]
    fn the_solidcore_build_keeps_every_command() {
        let caps = KernelCapabilities::all_supported();
        assert!(caps.all());
        for id in ["rcad.part.form", "rcad.part.inspect_wall_pairs"] {
            assert!(caps.supports_command(id), "{id} should stay visible");
        }
    }
}
