mod assembly;
mod cad;
mod com;
mod dependencies;
mod drawing;
mod model;
mod modeling;
mod output;
mod part;
mod profile;
mod worker;

use anyhow::Result;
use base64::{Engine, engine::general_purpose::STANDARD};
use model::*;
use rmcp::{
    ServerHandler, ServiceExt,
    handler::server::{router::tool::ToolRouter, wrapper::Parameters},
    model::{CallToolResult, ContentBlock, ServerCapabilities, ServerConfig},
    tool, tool_handler, tool_router,
};
use serde_json::Value;
use std::time::Duration;

#[derive(Clone)]
struct Server {
    tool_router: ToolRouter<Self>,
    busy: worker::Gate,
    timeout: Duration,
    watcher: modeling::DesignWatcher,
    spline_watcher: modeling::DesignWatcher,
    frame_watcher: modeling::DesignWatcher,
    rule_watcher: modeling::DesignWatcher,
    gestures: modeling::GestureRecorder,
}
fn error(e: impl std::fmt::Display) -> CallToolResult {
    CallToolResult::error(vec![ContentBlock::text(format!("{e:#}"))])
}
fn visual_result((report, png): (Value, Vec<u8>)) -> CallToolResult {
    let mut blocks = vec![ContentBlock::text(report.to_string())];
    if png.len() <= 4 * 1024 * 1024 {
        blocks.push(ContentBlock::image(STANDARD.encode(png), "image/png"));
    }
    CallToolResult::success(blocks)
}
fn json(v: Value) -> CallToolResult {
    CallToolResult::success(vec![ContentBlock::text(v.to_string())])
}

impl Server {
    fn no_automatic_edits(&self) -> Result<()> {
        for watcher in [
            &self.watcher,
            &self.spline_watcher,
            &self.frame_watcher,
            &self.rule_watcher,
        ] {
            anyhow::ensure!(
                watcher.status()?["running"] != true,
                "Stop live watches before replacing model files"
            );
        }
        anyhow::ensure!(
            self.gestures.status()?["running"] != true,
            "Stop view recording first"
        );
        Ok(())
    }
    // One dedicated STA per request. No IDispatch pointer crosses a thread boundary.
    // A timed-out operation keeps the gate until Inventor actually returns.
    async fn sta(
        &self,
        f: impl FnOnce() -> Result<CallToolResult> + Send + 'static,
    ) -> CallToolResult {
        self.sta_with_timeout(self.timeout, f).await
    }
    async fn sta_with_timeout(
        &self,
        timeout: Duration,
        f: impl FnOnce() -> Result<CallToolResult> + Send + 'static,
    ) -> CallToolResult {
        self.busy
            .run(timeout, move || {
                let _sta = com::Apartment::enter()?;
                f()
            })
            .await
            .unwrap_or_else(error)
    }
    async fn model(&self, job: Result<modeling::Job>) -> CallToolResult {
        match job.and_then(|j| {
            j.check()?;
            Ok(j)
        }) {
            Ok(j) => self.cad(move |a| j.execute(a)).await,
            Err(e) => error(e),
        }
    }
    async fn motion_group(
        &self,
        f: impl FnOnce(&com::Obj) -> Result<Value> + Send + 'static,
    ) -> CallToolResult {
        let timeout = worker::motion_timeout(
            std::env::var_os("INVENTOR_MCP_TIMEOUT_SECONDS").is_some(),
            self.timeout,
        );
        self.sta_with_timeout(timeout, move || Ok(json(f(&cad::connect()?)?)))
            .await
    }
    async fn cad(
        &self,
        f: impl FnOnce(&com::Obj) -> Result<Value> + Send + 'static,
    ) -> CallToolResult {
        self.sta(move || Ok(json(f(&cad::connect()?)?))).await
    }
}
#[tool_router]
impl Server {
    /// Filter faces or edges of an active part or saved IPT by type, normal, radius, closest distance, area or feature. Max/min axis order uses bounds centers.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_select_geometry(
        &self,
        Parameters(p): Parameters<modeling::Select>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::select(p)?))).await
    }
    /// Get tangential chain, inner and outer boundary edges or adjacent faces, plus mirrored candidates by bounds.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_adjacency(
        &self,
        Parameters(p): Parameters<modeling::Related>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::related(p)?))).await
    }
    /// Group inward cylindrical walls by diameter with axes and full-circle evidence.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_hole_groups(
        &self,
        Parameters(p): Parameters<modeling::Holes>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::holes(p)?))).await
    }
    /// Store native Inventor reference keys for selected face/edge indices on this computer. Returns opaque IDs for resolve_geometry.
    #[tool]
    async fn inventor_remember_geometry(
        &self,
        Parameters(p): Parameters<modeling::Remember>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::remember(p)?))).await
    }
    /// Rebind persisted geometry references on the same part after edits or reopening. Returns refreshed indices and geometry_version.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_resolve_geometry(
        &self,
        Parameters(p): Parameters<modeling::Resolve>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::resolve(p)?))).await
    }

    /// Compare a stored geometry signature against a body after edits. Returns native-key status, possible replacements, deviations and fingerprints. Never selects automatically.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_reference_candidates(
        &self,
        Parameters(p): Parameters<modeling::ReferenceCandidates>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::candidates(p)?))).await
    }
    /// Confirm one reviewed reference candidate by index and fingerprint. Requires search.source.geometry_version. Returns a verified local key and retains the old record. No CAD changes.
    #[tool]
    async fn inventor_rebind_geometry(
        &self,
        Parameters(p): Parameters<modeling::RebindGeometry>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::rebind(p)?))).await
    }

    /// List 1-based closed-profile paths before selecting contours for an extrusion or revolution.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_profile_contours(
        &self,
        Parameters(p): Parameters<modeling::Contours>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::contours(a, p)).await
    }
    /// Inspect health, ownership, parameters and dependents. Null means unavailable, not a missing dependency.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_feature_audit(
        &self,
        Parameters(p): Parameters<modeling::Audit>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::audit(a, p)).await
    }
    /// List derived IPT and IAM links of the active part: suppressed, missing or broken state, source path, reference features and the downstream features, sketches and work geometry built on them.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_external_links(
        &self,
        Parameters(p): Parameters<modeling::ExternalLinks>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::external_links(a, p)).await
    }
    /// Suppress or restore one derived component link in a transaction. Suppressing keeps the current geometry; restoring requires the source file and updates the part. Returns before and after link reports.
    #[tool]
    async fn inventor_external_link_state(
        &self,
        Parameters(p): Parameters<modeling::ExternalLinkState>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::external_link_state(a, p)).await
    }
    /// List corner seams, ripped corners, rips and lofted flanges of the active sheet metal part with the values sheet_edit can change: gap parameter, seam style, rip endpoints and side, and lofted flange sections. Reports the planes each feature produced, sheet thickness, bodies and the flat pattern.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_sheet_edits(
        &self,
        Parameters(p): Parameters<modeling::SheetEdits>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::sheet_edits(a, p)).await
    }
    /// Edit one existing sheet metal feature in place, in one transaction: a corner seam gap or style, a point to point rip's endpoints, gap or side, or a lofted flange section. Refused after geometry changes, for driven gap parameters and for gap measure. Rolls back unless the same feature stays healthy with the same thickness and the requested values read back.
    #[tool]
    async fn inventor_sheet_edit(
        &self,
        Parameters(p): Parameters<modeling::SheetEdit>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::sheet_edit(a, p)).await
    }
    /// Compare [primary, opposite] angular coverage offline or read existing revolutions for a fingerprinted feature_history revolution_angles edit. Omit opposite_feature for a single native two-direction feature or a sector_revolve driven start plane.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_revolution_plan(
        &self,
        Parameters(p): Parameters<modeling::RevolutionPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::revolution_plan(p)?)))
            .await
    }
    /// Edit extent or profile, reorder features, copy, reattach, retain inputs on delete, create a folder or move End of Part. Refresh indices afterwards.
    #[tool]
    async fn inventor_feature_history(
        &self,
        Parameters(p): Parameters<modeling::History>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::history(a, p)).await
    }
    /// List model states and active name for a part or assembly.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_model_states(
        &self,
        Parameters(p): Parameters<modeling::StateList>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::states(a, p)).await
    }
    /// Create, copy, rename or activate a model state. Activation switches context. Inspect again.
    #[tool]
    async fn inventor_edit_model_state(
        &self,
        Parameters(p): Parameters<modeling::StateEdit>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::state_edit(a, p)).await
    }

    /// Inspect named 3D sketch geometry, point counts, coordinates and constraint status by kind.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_spatial_entities(
        &self,
        Parameters(p): Parameters<modeling::SpaceInfo>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::space_info(a, p)).await
    }

    /// Read local Inventor thread or clearance XLS standards without Excel. Omit sheet to discover tables. Values from source data, not a design recommendation.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_fastener_catalog(
        &self,
        Parameters(p): Parameters<modeling::Catalog>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::catalog(p)?))).await
    }

    /// Create separate IPTs from saved solid bodies in a fresh output folder. Optionally create a grounded IAM. Leaves generated files open and retains partial output on failure.
    #[tool]
    async fn inventor_make_components(
        &self,
        Parameters(p): Parameters<modeling::ComponentSet>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::components(a, p)).await
    }

    /// List part work surfaces. Supply target and selection to page through their geometry.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_surface_info(
        &self,
        Parameters(p): Parameters<modeling::SurfaceInfo>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::surface_info(a, p)).await
    }
    /// Find closed paths across bodies and work surfaces, skipping coincident seams by default. With route, pick the shortest unambiguous loop enclosing a point in a plane. Review the ring with inventor_patch_plan before editing.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_patch_paths(
        &self,
        Parameters(p): Parameters<modeling::PatchPaths>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::patch_paths(p)?))).await
    }
    /// Preview cross-body rings, holes and optional nested islands or disjoint regions. Checks projected crossings, containment and clearance. Apply surface_input via inventor_surface only after checking the outline.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_patch_plan(
        &self,
        Parameters(p): Parameters<modeling::PatchPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::patch_plan(p)?))).await
    }
    /// Discover inner face loops and closed free boundaries on an IPT. Excludes face exteriors and only prepares a cap for a verified free rim. Review the returned outline before passing surface_input to inventor_surface.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_cap_plan(
        &self,
        Parameters(p): Parameters<modeling::CapPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::cap_plan(p)?))).await
    }
    /// Preview a boundary patch spanning two ordered open edge chains on a saved or active IPT. Checks projected crossings, direction, folded strips and span. Apply returned surface_input using inventor_surface on the same active part.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_bridge_plan(
        &self,
        Parameters(p): Parameters<modeling::BridgePlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::bridge_plan(p)?))).await
    }
    /// Automatically order and compare two pools of trimmed edges, including split seams across multiple work surfaces. Reads a saved or active IPT. Inspect matches, ambiguity and bounds before using the optional stitch_input with inventor_surface.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_match_seams(
        &self,
        Parameters(p): Parameters<modeling::MatchSeams>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::match_seams(p)?))).await
    }
    /// Screen boundary pairs by endpoint distance on a saved or active part. Set chain_search.max_edges for one-to-many candidates across two or more sheet bodies. Check edge_gap before stitching.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_surface_gaps(
        &self,
        Parameters(p): Parameters<modeling::GapRequest>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::gaps(p)?))).await
    }

    /// In turned mode, a perpendicular through bore may cross inner shoulders when both branches pass fully across them. A partial lumen opening must stay on the central land. Inspect crossed_inner_shoulders.
    /// Recover line/arc extrusions, slots, bosses, pointed and stepped bores, internal grooves, tapered transitions, double-ended counterbores and countersinks, full revolutions (including external cones), cross holes in rectangular stock, and 1-16 transverse through holes (centered, eccentric or oblique) in shafts or sleeves (equal X/Y scale, including a checked pair at one station or a perpendicular drill crossing inner or outer shoulders) from a metric STEP solid, saved IPT or live part. Saved or live IPT parts can also recover regular prismatic solids trimmed by coaxial end cones. Use equal radial scaling for these. Mode auto also recovers closed planar polyhedra and hybrid parts with slanted planes, cylindrical flanks and multi-axis bores. Use hybrid for a planar base plus exact arc and bore features, including inward cylinders clipped by oblique exterior planes. Use rounded for coaxial ring blends with optional longitudinal flat or centered end slot. Edit their dimensions with round_cut. Use additional_bodies for planar IPT solids. Plan optional local XYZ scaling and diameter and shoulder edits on axial bores (bore_stages), or diameter changes on turned cylinders. Returns a new-part recipe and fingerprint. No writes.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_reconstruct_plan(
        &self,
        Parameters(p): Parameters<modeling::Reconstruct>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::reconstruct_plan(p)?)))
            .await
    }
    /// Re-read the reviewed geometry and build in a new unsaved IPT. Verify solid count, range, volume and hole parameters inside the transaction. Does not edit the source.
    #[tool]
    async fn inventor_reconstruct_part(
        &self,
        Parameters(p): Parameters<modeling::ReconstructApply>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::reconstruct_part(a, p)).await
    }
    /// Classify analytic regions of native or imported bodies. Candidates only, including bores, bosses, rounds and tapers.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_recognize_geometry(
        &self,
        Parameters(p): Parameters<modeling::Recognition>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::recognize(p)?))).await
    }
    /// Audit shell closure, face areas, edge tolerances, oriented box and available mass/inertia on an active part or saved IPT.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_body_metrics(
        &self,
        Parameters(p): Parameters<modeling::Metrics>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::metrics(p)?))).await
    }

    /// Offline cycle detection and dependency order for named numeric parameter expressions.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_analyze_formulas(
        &self,
        Parameters(p): Parameters<modeling::Graph>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::analyze(p)?))).await
    }
    /// Atomically edit part or assembly numeric expressions in dependency order. Verify exact previous expressions and optional length bounds.
    #[tool]
    async fn inventor_batch_parameters(
        &self,
        Parameters(p): Parameters<modeling::BatchParameters>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::batch_parameters(a, p)).await
    }
    /// Change length tolerance, fit, nominal/limit basis or multi-value choices for a named parameter.
    #[tool]
    async fn inventor_parameter_options(
        &self,
        Parameters(p): Parameters<modeling::ParameterOptions>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::options(a, p)).await
    }
    /// Write an independent XLSX design table into a new output folder. Use design_preview after editing a variant.
    #[tool]
    async fn inventor_design_export(
        &self,
        Parameters(p): Parameters<modeling::DesignExport>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::excel_export(a, p)).await
    }
    /// Preview changes and hash an XLSX variant. Use the Parameters sheet and plain expression strings.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_design_preview(
        &self,
        Parameters(p): Parameters<modeling::DesignRead>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::design_preview(p)?)))
            .await
    }
    /// Apply an inspected design variant after workbook SHA-256, expected units and formula checks.
    #[tool]
    async fn inventor_design_apply(
        &self,
        Parameters(p): Parameters<modeling::DesignApply>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::design_apply(a, p)).await
    }
    /// Compare one XLSX variant, the exported Expected values and the active IPT/IAM or a verified parameter snapshot. Supply explicit resolutions only for simultaneous conflicting edits.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_design_compare(
        &self,
        Parameters(p): Parameters<modeling::SyncReview>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::design_compare(p)?)))
            .await
    }
    /// Apply a reviewed three-way merge, saving a new Parameters workbook, snapshot and backups. Snapshot mode never changes Inventor. Optional watch edits the managed copy and active model bidirectionally.
    #[tool]
    async fn inventor_design_sync(
        &self,
        Parameters(p): Parameters<modeling::SyncApply>,
    ) -> CallToolResult {
        let watcher = self.watcher.clone();
        let gate = self.busy.clone();
        self.sta(move || Ok(json(modeling::design_sync(p, &watcher, gate)?)))
            .await
    }

    /// Review a coordinated material and Parameters XLSX sync for 1-16 visible, saved, clean independent IPTs. Use exact document IDs. Each part has its own workbook or material or both. Review conflicts, replacement paths and current hashes before publishing.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_design_group_plan(
        &self,
        Parameters(p): Parameters<modeling::GroupReview>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::design_group_plan(a, p))
            .await
    }
    /// Stage all reviewed IPTs in isolation. Save full before and after images, close and replace only changed targets IN PLACE, reopen and verify. Requires a fresh fingerprint and new run_id. A checkpoint_after deliberately pauses after that many document pairs. Use design_recovery_plan to resume or restore.
    #[tool(annotations(destructive_hint = true))]
    async fn inventor_design_group_sync(
        &self,
        Parameters(p): Parameters<modeling::GroupSync>,
    ) -> CallToolResult {
        if let Err(e) = self.no_automatic_edits() {
            return error(e);
        }
        self.motion_group(move |a| modeling::design_group_sync(a, p))
            .await
    }
    /// Save complete, byte-verified native copies of visible, saved, clean standalone IPTs and optional closed XLSX files in a new recovery set. Retain the returned manifest hash and targets for design_recovery_plan. No model change.
    #[tool]
    async fn inventor_snapshot_models(
        &self,
        Parameters(p): Parameters<modeling::ModelSnapshot>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::snapshot_models(a, p))
            .await
    }
    /// Inspect an interrupted or completed sync or a full model snapshot by run_id. Repeat the exact target paths in order. Choose restore or resume. Reports per-file hashes and conflicts. Save and close or reopen cleanly if a document is dirty.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_design_recovery_plan(
        &self,
        Parameters(p): Parameters<modeling::RecoveryReview>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::design_recovery_plan(a, p))
            .await
    }
    /// Publish a reviewed recovery in place. Requires review and its current fingerprint. Restores whole IPT and XLSX files or resumes an interrupted group. Clean visible parts are reopened. Unknown third-party changes block group recovery. Snapshot restoration preserves displaced files for undo.
    #[tool(annotations(destructive_hint = true))]
    async fn inventor_design_recover(
        &self,
        Parameters(p): Parameters<modeling::RecoveryApply>,
    ) -> CallToolResult {
        if let Err(e) = self.no_automatic_edits() {
            return error(e);
        }
        self.motion_group(move |a| modeling::design_recover(a, p))
            .await
    }
    /// Start sampling pan, zoom and orbit of the active orthographic Inventor view. Only model camera samples are recorded. Keep the same document, projection and viewport aspect.
    #[tool]
    async fn inventor_gesture_start(
        &self,
        Parameters(p): Parameters<modeling::GestureStart>,
    ) -> CallToolResult {
        let g = self.gestures.clone();
        let gate = self.busy.clone();
        self.cad(move |a| g.start(a, p, gate)).await
    }
    /// Inspect this process's view recorder. After stopping wait for complete and retain path and sha256.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_gesture_status(&self) -> CallToolResult {
        self.gestures.status().map_or_else(error, json)
    }
    /// Finish this recording by recording_id and flush the camera trace.
    #[tool]
    async fn inventor_gesture_stop(
        &self,
        Parameters(p): Parameters<modeling::GestureStop>,
    ) -> CallToolResult {
        self.gestures.stop(p).map_or_else(error, json)
    }
    /// Verify and replay a recorded camera path on the original unchanged active model. Set validate_only to verify a trace offline. No keyboard, UI commands or model edits.
    #[tool]
    async fn inventor_gesture_replay(
        &self,
        Parameters(p): Parameters<modeling::GestureReplay>,
    ) -> CallToolResult {
        let g = self.gestures.clone();
        if p.validate_only {
            return g.validate(p).map_or_else(error, json);
        }
        self.motion_group(move |a| g.replay(a, p)).await
    }
    /// Inspect the current process's continuous design sync, revisions, managed workbook and conflicts. No model access.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_design_watch_status(&self) -> CallToolResult {
        self.watcher.status().map_or_else(error, json)
    }
    /// Stop automatic design updates. Any in-flight synchronization finishes before shutdown.
    #[tool]
    async fn inventor_stop_design_watch(
        &self,
        Parameters(p): Parameters<modeling::StopDesignWatch>,
    ) -> CallToolResult {
        self.watcher.stop(p).map_or_else(error, json)
    }
    /// Attach a trusted native Inventor-format Excel parameter table at a start cell. Distinct layout from design_export.
    #[tool]
    async fn inventor_link_excel(
        &self,
        Parameters(p): Parameters<modeling::ExcelLink>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::link_excel(a, p)).await
    }

    /// Inspect metadata and SHA-256 for a named existing internal iLogic rule in a trusted document.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_ilogic_info(
        &self,
        Parameters(p): Parameters<modeling::RuleInspect>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::rule_info(a, p)).await
    }
    /// Execute only an explicitly requested, trusted internal rule with the exact inspected SHA-256. Rules may affect external files. No automatic retry or rollback.
    #[tool]
    async fn inventor_run_ilogic(
        &self,
        Parameters(p): Parameters<modeling::RuleRun>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::run_rule(a, p)).await
    }
    /// Inspect an active or saved IPT. Identify a factory/member, list rows, and optionally capture a row snapshot for ipart_plan.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_ipart_inspect(
        &self,
        Parameters(p): Parameters<modeling::IPartInspect>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::ipart_inspect(p)?)))
            .await
    }
    /// Offline iPart member preview from an inspected row snapshot. Check column overrides and file conflicts. Review output path before creating.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_ipart_plan(
        &self,
        Parameters(p): Parameters<modeling::IPartReview>,
    ) -> CallToolResult {
        match modeling::ipart_plan(&p) {
            Ok(r) => json(r),
            Err(e) => error(e),
        }
    }
    /// Create one linked member of a saved, clean active factory after ipart_plan. Standard IPT uses Inventor's cache. Custom IPT uses a fresh output directory. Persistent side effects.
    #[tool(annotations(destructive_hint = true))]
    async fn inventor_ipart_create(
        &self,
        Parameters(p): Parameters<modeling::IPartCreate>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::ipart_create(a, p)).await
    }
    /// Preview up to 16 iPart members from one factory. Report new, verified and blocked files, conflicts and a state-bound batch fingerprint.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_ipart_batch_plan(
        &self,
        Parameters(p): Parameters<modeling::IPartBatch>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::ipart_batch_plan(&p.reviews)?)))
            .await
    }
    /// Create reviewed iPart members in order, skipping verified files. Persistent writes. Replan after any interruption, no automatic file rollback.
    #[tool(annotations(destructive_hint = true))]
    async fn inventor_ipart_batch_create(
        &self,
        Parameters(p): Parameters<modeling::CreateIPartBatch>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::ipart_batch_create(a, p)).await
    }
    /// Preflight an ordered set of 2-16 iPart reviews across at least two factories. Inspect conflicts, receipts and the state fingerprint before generation.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_ipart_multi_batch_plan(
        &self,
        Parameters(p): Parameters<modeling::IPartMultiBatch>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::ipart_multi_batch_plan(p)?)))
            .await
    }
    /// Create reviewed standard and custom members across open saved factories, restoring the original active document. Successful writes persist. Replan to resume.
    #[tool(annotations(destructive_hint = true))]
    async fn inventor_ipart_multi_batch_create(
        &self,
        Parameters(p): Parameters<modeling::CreateIPartMultiBatch>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::ipart_multi_batch_create(a, p))
            .await
    }
    /// List full iPart occurrence paths, native member rows, linked factories, part numbers, placements and enabled BOM views of a saved clean IAM.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_ipart_routes_audit(
        &self,
        Parameters(p): Parameters<modeling::IPartRoutesAudit>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::ipart_routes_audit(a, p))
            .await
    }
    /// Review oblique scaling and optional shear of 1 to 16 solids in a saved, clean active IPT. One fixed point and local frame are shared by every body.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_affine_bodies_plan(
        &self,
        Parameters(p): Parameters<modeling::AffineBodies>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::affine_bodies_plan(a, p))
            .await
    }
    /// Build the reviewed NURBS solids in a private metric IPT, reopen and verify them, then discard the files. Requires the Inventor STEP translator.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_affine_bodies_trial(
        &self,
        Parameters(p): Parameters<modeling::ApplyAffineBodies>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::affine_bodies_trial(a, p))
            .await
    }
    /// Export reviewed scaled or sheared solids as independent base bodies in a new IPT. The original feature tree and external links are not copied.
    #[tool(annotations(destructive_hint = true))]
    async fn inventor_affine_bodies_export(
        &self,
        Parameters(p): Parameters<modeling::ApplyAffineBodies>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::affine_bodies_export(a, p))
            .await
    }
    /// Review up to 32 row switches in a saved clean IAM. Select nested paths or all instances of a shared IPT. Review aliases, destinations, BOM and fingerprint.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_ipart_routes_plan(
        &self,
        Parameters(p): Parameters<modeling::IPartRoutes>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::ipart_routes_plan(a, p))
            .await
    }
    /// Test the reviewed iPart routes in private IAM copies. Reopen and check placements, linked members, BOM and source hashes, then discard the copies.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_ipart_routes_trial(
        &self,
        Parameters(p): Parameters<modeling::EditIPartRoutes>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::ipart_routes_trial(a, p))
            .await
    }
    /// Export new IAMs with reviewed iPart replacements. Original IPT and IAM files stay unchanged. Keep referenced members and factories available.
    #[tool(annotations(destructive_hint = true))]
    async fn inventor_ipart_routes_export(
        &self,
        Parameters(p): Parameters<modeling::EditIPartRoutes>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::ipart_routes_export(a, p))
            .await
    }
    /// Offline comparison of two iPart factory row snapshots. Show cell changes, custom inputs in factory order and standard member file names.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_ipart_compare_rows(
        &self,
        Parameters(p): Parameters<modeling::CompareIPartRows>,
    ) -> CallToolResult {
        match modeling::compare_ipart_rows(p) {
            Ok(r) => json(r),
            Err(e) => error(e),
        }
    }
    /// Review a linked top-level iPart in the active assembly or an active custom member IPT. Include occurrence name only for assemblies. Returns a state fingerprint.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_ipart_switch_plan(
        &self,
        Parameters(p): Parameters<modeling::SwitchReview>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::ipart_switch_plan(a, &p)).await
    }
    /// Change a linked iPart row from a fresh switch plan. Check transforms and assembly relationships before commit. Inventor may write a member file outside the transaction.
    #[tool(annotations(destructive_hint = true))]
    async fn inventor_ipart_switch(
        &self,
        Parameters(p): Parameters<modeling::SwitchIPart>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::ipart_switch(a, p)).await
    }
    /// List iPart factory member rows and the default member.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_ipart_rows(
        &self,
        Parameters(p): Parameters<modeling::FactoryInfo>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::factory_info(a, p)).await
    }
    /// Change the default iPart factory row with an expected-member guard.
    #[tool]
    async fn inventor_ipart_select(
        &self,
        Parameters(p): Parameters<modeling::FactoryRow>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::factory_row(a, p)).await
    }
    /// Move an existing single-sketch iFeature to a parallel work plane or planar face of an independent IPT. Match a trusted IDE by hash, template identity and placed dimensions. Preserve the in-plane origin unless origin_mm is supplied. Preview first. Commit with fingerprint rechecks placement and downstream history and leaves the document unsaved.
    #[tool]
    async fn inventor_rebind_ifeature(
        &self,
        Parameters(p): Parameters<modeling::RebindIFeature>,
    ) -> CallToolResult {
        if let Err(e) = p.validate() {
            return error(e);
        }
        self.motion_group(move |a| modeling::rebind_ifeature(a, p))
            .await
    }
    /// Inspect trusted IDE input kinds, accepted geometry, defaults, dimension limits, file hash and table members. Optionally validate dimension expressions on a detached definition without placing the feature. Optional row and zero-based offsets.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_ifeature_inputs(
        &self,
        Parameters(p): Parameters<modeling::FeatureFile>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::feature_inputs(a, p)).await
    }
    /// List document or library appearance names before applying styles.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_appearances(
        &self,
        Parameters(p): Parameters<modeling::Materials>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::appearances(a, p)).await
    }
    /// Validate and save typed model steps to a fresh local JSON file. Returns path and content hash.
    #[tool]
    async fn inventor_record_recipe(
        &self,
        Parameters(p): Parameters<modeling::RecordRecipe>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::record(p)?))).await
    }
    /// Run a trusted recorded recipe once per request_id. Repeats return the original receipt. Ambiguous completion blocks retry. Optional visual_check saves a fitted PNG. baseline verifies a 1280x960 reference before building and compares it after success.
    #[tool]
    async fn inventor_play_recipe(
        &self,
        Parameters(p): Parameters<modeling::Playback>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::playback(a, p)).await
    }
    /// Record a selected ordered set of numeric parameters for verification and rollback.
    #[tool]
    async fn inventor_snapshot_parameters(
        &self,
        Parameters(p): Parameters<modeling::ParameterSnapshot>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::take_snapshot(a, p)).await
    }
    /// Restore a numeric parameter snapshot after verifying a fresh snapshot hash of the same ordered names.
    #[tool]
    async fn inventor_restore_parameters(
        &self,
        Parameters(p): Parameters<modeling::ParameterRestore>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::restore(a, p)).await
    }

    /// Watch the last independent MCP rule fillet in an active, independent IPT. Requires binding_sha256 from rule_fillet_saved, a bounded edge count and minimum excluded count. A stable geometry change triggers a private trial and can replace the fillet, changing its native identity. Does not save. Stops on conflict or MCP shutdown.
    #[tool]
    async fn inventor_watch_rule_fillet(
        &self,
        Parameters(p): Parameters<modeling::RuleWatch>,
    ) -> CallToolResult {
        let watcher = self.rule_watcher.clone();
        let gate = self.busy.clone();
        self.cad(move |a| modeling::watch_rule_fillet(a, p, &watcher, gate))
            .await
    }
    /// Inspect a process-local rule fillet watch, automatic replacements and latest event.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_rule_watch_status(&self) -> CallToolResult {
        self.rule_watcher.status().map_or_else(error, json)
    }
    /// Stop a rule fillet watch by watch_id. Check status until the worker exits.
    #[tool]
    async fn inventor_stop_rule_watch(
        &self,
        Parameters(p): Parameters<modeling::StopDesignWatch>,
    ) -> CallToolResult {
        self.rule_watcher.stop(p).map_or_else(error, json)
    }
    /// Move an interior 3D fit point with an active tangent handle and recalibrate its full span. Optional new length and tangent. Supply geometry_version and fingerprint from inspect_fit_spline. Independent IPT, ungrounded pivot, no driving dimensions. Default private preview, commit=true changes the part without saving.
    #[tool]
    async fn inventor_move_fit_pivot(
        &self,
        Parameters(p): Parameters<modeling::FitPivotMove>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::move_fit_pivot(a, p)).await
    }
    /// List native Freeform and Rule Fillet features in the active IPT. Use specialized.kind for boss, grill, lip, rest, snap_fit or freeform. Get the inventory first. Use specialized.inspect for the named node or specialized.begin for an explicit interactive handoff with the fresh fingerprint. Verify the new node after finishing in Inventor. Use specialized.inspect.change to trial independent mm or deg dimensions on an existing saved plastic feature, then commit with the same fingerprint. For linked mm dimensions include driver_hash from driver.reference_hash and target every reader of that user length to change the driver while preserving the expressions. Use specialized.inspect.probes_mm=[] to capture Freeform face samples, then supply them after editing for trimmed face deviations. In the open editor, edit.enter=true with inspect_active=true reads current command availability and the public selection only. For a separate interactive request, use interactive_command such as match, edit_match or toggle_render_mode. Check the editor before and after dispatch. With output_face and a fresh geometry_version, inspect one resulting B-rep face, including B-spline poles, weights, knots or the analytic radius. Use creator_hash to check attribution. output_face.preview samples point and weight edits on an untrimmed open carrier without writing. Use rule_inspection to read and verify a named rule_fillet or fillet with its parameters and remaining faces. Use begin_rule_fillet only for an explicit interactive handoff in visible Inventor. Finish source and exclusion selection in the native dialog and refresh the inventory. Save the independent single-state IPT before resizing or adding a sheet. Optional rule_inspection.resize trials or commits a single independent metric radius on an existing native rule with verified feature and parameter keys. Use output_face.sheet with preview to trial an independent untrimmed rational sheet, commit with trial fingerprint. Read sheets via output_face.work_surface. To hand off manual control point editing, pass edit with the exact Freeform name, reference_hash, geometry_version and enter=true. enter=false finishes the active native edit. Use cage for persisted TS0200 positions and weights in a saved standalone single-Form IPT. Preview cage.change with source_sha256; supply its fingerprint as confirm_copy to regenerate, verify and save a new editable IPT. The original is never saved.
    #[tool]
    async fn inventor_native_forms(
        &self,
        Parameters(p): Parameters<modeling::NativeForms>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::native_forms(a, p))
            .await
    }
    /// Sweep independent IPT edges at proportional rolling-ball radii. Detect initial overlap, carrier collapse, end-face runout, vertex and remote contact, competing setbacks and changes of contact status. Read unresolved intervals and measurement scope before native trials.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_fillet_envelope(
        &self,
        Parameters(p): Parameters<modeling::FilletEnvelope>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::fillet_envelope(p)?)))
            .await
    }
    /// Find distinct tangent rolling-ball centers on IPT B-spline supports by native surface parameter search. Track a selected center through a radius and edge section sequence. This does not certify branch completeness or blend feasibility.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_fillet_branches(
        &self,
        Parameters(p): Parameters<modeling::FilletBranches>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::fillet_branches(p)?)))
            .await
    }
    /// Repair a distance extrusion profile, including a lost loop in an independent IPT. Select its original sketch or project closed paths from an earlier sketch with native links. Preview reopens a private copy and verifies feature keys, depth, links and total volume. Supply expected_identity to commit without saving.
    #[tool]
    async fn inventor_rebind_extrusion(
        &self,
        Parameters(p): Parameters<modeling::ProfileRebind>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::rebind_extrusion(a, p))
            .await
    }
    /// Export an extrusion profile repair using the reviewed identity from inventor_rebind_extrusion. Project earlier sketch geometry if needed, then reopen and verify the private IPT. Leaves the active source unchanged.
    #[tool]
    async fn inventor_rebind_extrusion_export(
        &self,
        Parameters(p): Parameters<modeling::ProfileRebindExport>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::rebind_extrusion_export(a, p))
            .await
    }
    /// Preview stitching 2 to 64 independent imported sheet bases on a private copy. Review seams, remaining openings and patch_loops. For partial straight or circular seams, piece i spans points_mm[i-1] to points_mm[i] on its split_edges entry. Arc pieces include midpoints_mm[i-1]. Compare remaining_edges with joined_free_edges after native merging. Use plan_sha256 with stitch_sheets in repair_import. Leaves the active source unchanged.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_import_stitch_plan(
        &self,
        Parameters(p): Parameters<modeling::ImportOpenings>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::import_stitch_plan(a, p))
            .await
    }
    /// Group free planar loops into patches on an imported sheet. Review each outer loop, preserved holes, net area and loop perimeters. Copy patch_loops exactly into cap_regions. Read only.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_import_patch_regions(
        &self,
        Parameters(p): Parameters<modeling::ImportOpenings>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::import_patch_regions(a, p))
            .await
    }
    /// List free planar opening IDs on one unlinked imported IPT sheet. Inspect perimeter, area, orientation and line or arc geometry before choosing cap_openings in repair_import. Read only, no repair trial.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_import_openings(
        &self,
        Parameters(p): Parameters<modeling::ImportOpenings>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::import_openings(a, p))
            .await
    }
    /// Set infer_regions=true to search for a unique partition into disjoint solids. Each opening must be an isolated planar rim on one branch sheet unless you explicitly confirm infer_mixed_rims=true to bridge sheets at verified branch junctions with unambiguous rim pairing. Detached shells must be closed. Add nested_voids=true to classify separate strictly enclosed cavities and islands after resolving the branch exteriors. Split a mesh into independently checked shells at shared vertices and branching edges. A unique orientable branch assignment can join multiple open sheets. To disambiguate a branch, pass region_faces grouping every surviving source triangle exactly once. To classify strictly separated shells by alternating material and void, set nested_voids=true and inspect material_plan. Each returned shape is one positive shell. Subtract only the listed voids for each body. Inspect branch_resolution and source_faces before confirming. Preview all regions and free rims, then supply the partition fingerprint and every fill_loops ID to get one shape per region. Never combines the regions or edits a document.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_mesh_partition(
        &self,
        Parameters(p): Parameters<modeling::MeshPartition>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::mesh_partition(p)?)))
            .await
    }
    /// Repair a saved independent IPT. For multiple sheet bases use stitch_sheets from import_stitch_plan. For one base use cap for one rim, cap_openings for disks or cap_regions from import_patch_regions to preserve holes. Heal selected solid faces by redefining the same base. Preview verifies volume and reopens a private copy. Review the identity before committing without saving.
    #[tool]
    async fn inventor_repair_import(
        &self,
        Parameters(p): Parameters<modeling::ImportRepair>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::repair_import(a, p))
            .await
    }
    /// Export a verified private IPT from inventor_repair_import using its reviewed identity. Reopen and check the repaired solid. Leave the active source unchanged.
    #[tool]
    async fn inventor_repair_import_export(
        &self,
        Parameters(p): Parameters<modeling::ImportRepairExport>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::repair_import_export(a, p))
            .await
    }
    /// Preview mesh cleanup and planar hole filling on triangles, a cage, STL, OBJ or an IPT. For intersecting capped shells inspect winding_review, especially retained and buried areas per loop. Check blockers, warnings and loop IDs. Supply the same fingerprint and all reviewed fill_loops (empty for closed input) to return one verified shape without modifying the source.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_mesh_repair(
        &self,
        Parameters(p): Parameters<modeling::MeshRepair>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::mesh_repair(p)?))).await
    }
    /// Inspect intersecting triangles or nearby disjoint facets of a local STL/OBJ, a cage or an IPT body. Optional bounded material extraction returns a verified polygon shape without modifying the source. Use solidify for intersecting winding cells or STEP sheets. Preview first, then confirm_copy for a separate STEP.
    #[tool(annotations(read_only_hint = false, destructive_hint = false))]
    async fn inventor_mesh_heal(
        &self,
        Parameters(p): Parameters<modeling::MeshHeal>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::mesh_heal(p)?))).await
    }
    /// Read a closed polygon OBJ frame with optional scale and SHA guard. Preserve control vertices and polygon loops for cage editing. No T-spline weights.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_import_frame(
        &self,
        Parameters(p): Parameters<modeling::FrameImport>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::import_frame(p)?))).await
    }
    /// Apply edits to a polygon control frame and return the updated shape for cage_solid or cage_redefine. Optional export writes a fresh millimetre OBJ.
    #[tool]
    async fn inventor_control_frame(
        &self,
        Parameters(p): Parameters<modeling::ControlFrame>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::control_frame(p)?)))
            .await
    }
    /// Reflow one unrotated text box per existing sketch on dedicated fixed work planes. Open planar guide and from_mm in model space. Length fractions default to equal interval midpoints. Preview and supply expected_identity to commit without saving.
    #[tool]
    async fn inventor_reflow_path_text(
        &self,
        Parameters(p): Parameters<modeling::PathTextReflow>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::reflow_path_text(a, p)).await
    }
    /// Edit the original open control spline. Set native_basis=true for exact cubic knot removal or relocation. Add preserve_grounded=true for compatible fixed interior controls whose point and ground identities must survive. Use preserve_bindings=true instead of preserve_grounded to protect compatible inner controls with supported point dimensions, planar alignments or shared straight lines in a saved IPT. For set_pole moves, solve_bindings=true with preserve_bindings updates supported point distances. Only independent mm literals are written. Set preserve_formulas=true with solve_bindings and target all connected point distances on this spline to keep native expressions and verify the original dependency graph. For linked independent user lengths supply user_lengths with the reviewed parameter keys, expressions, reader keys and target lengths from inspect_control_spline. Default uses a refined polynomial approximation that retains surplus knots. Neither mode writes native weights. Preview first using inspect_control_spline. Commit does not save.
    #[tool]
    async fn inventor_reshape_control(
        &self,
        Parameters(p): Parameters<modeling::ControlShape>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::reshape_control(a, p))
            .await
    }
    /// Create and verify a cylindrical sheet roll on XY using a native single-arc contour flange. Requires an independent blank sheet metal IPT and geometry_version from sheet_edits. Checks radii, folded volume, developed length, and refold. Trial by default. This does not create a ContourRollFeature.
    #[tool]
    async fn inventor_rolled_sheet(
        &self,
        Parameters(p): Parameters<modeling::RolledSheet>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::rolled_sheet(a, p)).await
    }
    /// Read the embedded MCP control cage and native base solid of a standalone part. Returns the editable Shape, geometry version and digest. No Inventor Freeform control points are exposed.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_cage_control(
        &self,
        Parameters(p): Parameters<modeling::CageControl>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::cage_control(a, p)).await
    }
    /// Redefine a standalone MCP cage base solid in place with an edited Shape from cage_control. Requires the recorded digest and current geometry_version. Trial on a private copy by default.
    #[tool]
    async fn inventor_cage_redefine(
        &self,
        Parameters(p): Parameters<modeling::CageRedefine>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::cage_redefine(a, p)).await
    }
    /// Check every control mesh triangle, including adjacent folds, for a requested vertex motion. Reports the full deformation or a smaller verified displacement after backtracking, with the resulting closed Shape for cage_solid or cage_redefine. Pure geometry, no CAD write.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_cage_repair(
        &self,
        Parameters(p): Parameters<modeling::CageRepair>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::cage_repair(p)?))).await
    }
    /// Optional bounds request interval enclosures for curvature and selected face distances. Set bounds.analytic_walls for cylinders, spheres and regular ring tori and bounds.tight_trims for supported edge bounds and axial and radial curvature bounds on trimmed ring tori, including near-parabolic rims. A trim_edge witness indexes an edge of that face. Inspect trim_exclusions and coverage before interpreting these as wall thickness. Inspect the whole solid with the Inventor level-7 validity test, opposing wall search and face curvature checks. Read the reported coverage before interpreting a minimum. Saved or active IPT.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_body_extrema(
        &self,
        Parameters(p): Parameters<modeling::BodyExtrema>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::body_extrema(p)?))).await
    }
    /// Attach a native millimetre length driver and optional angular dimension to an active 3D fit handle with grounded fit points, calibrated against its measured span. Uses a private copy first. Supply the current inspect_fit_spline fingerprint. Set commit=true to apply to the active independent IPT. Does not save.
    #[tool]
    async fn inventor_fit_handle_driver(
        &self,
        Parameters(p): Parameters<modeling::FitHandleDriver>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::fit_handle_driver(a, p)).await
    }
    /// Trial a fit split station refresh on the active IPT. Supply station_binding from split_fit_spline, a movement cap and optionally reviewed parameter edits. Recomputes cut points on a private copy, verifies retained pieces and checks that the source is unchanged.
    #[tool]
    async fn inventor_fit_stations_review(
        &self,
        Parameters(p): Parameters<modeling::StationReview>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::fit_stations_review(a, p)).await
    }
    /// Commit the reviewed parameter and fit station update in one transaction. Revalidates the model, bound cut points, source curve and retained splines. Does not save.
    #[tool]
    async fn inventor_fit_stations_apply(
        &self,
        Parameters(p): Parameters<modeling::StationApply>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::fit_stations_apply(a, p)).await
    }
    /// Follow fit stations after two stable idle polls. Requires an initially synchronized station_binding and a movement cap. Shares spline_watch_status and stop_spline_watch. Modifies the active IPT without saving. Stops on conflict or shutdown.
    #[tool]
    async fn inventor_watch_fit_stations(
        &self,
        Parameters(p): Parameters<modeling::StationWatch>,
    ) -> CallToolResult {
        let watcher = self.spline_watcher.clone();
        let gate = self.busy.clone();
        self.cad(move |a| modeling::watch_fit_stations(a, p, &watcher, gate))
            .await
    }
    /// Find an orthogonal ellipse's contacts with a planar or spatial fitted spline. Isolates span roots, tangencies and ambiguous overlap, maps accepted cuts to fit_split_plan and checks retained pieces. No document required.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_fit_ellipse_contacts(
        &self,
        Parameters(p): Parameters<modeling::FitEllipseContacts>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::fit_ellipse_contacts(p)?)))
            .await
    }
    /// Read an existing IPT fillet's smaller principal radius along a projected polyline guide or one native edge. Refine sampled turning points on the actual face. No global bound or feature interpolation is assumed.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_fillet_extrema(
        &self,
        Parameters(p): Parameters<modeling::FilletExtrema>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::fillet_extrema(p)?)))
            .await
    }
    /// Trace one IPT edge, optionally with its tangent chain, at one or more increasing rolling-ball radii. Returns junction angles, material-side contact, remote interference, trim changes and unresolved intervals. Check scope, sampling and warnings before native trials.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_fillet_trace(
        &self,
        Parameters(p): Parameters<modeling::FilletTrace>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::fillet_trace(p)?))).await
    }
    /// Find the first observed failure bracket for proportional scaling of a round blend, including variable controls and setbacks. Tests each scale on a fresh private copy of an independent active IPT, checks recovery and detects sampled returns to success. No commit.
    #[tool]
    async fn inventor_blend_limit(
        &self,
        Parameters(p): Parameters<modeling::BlendLimit>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::blend_limit(a, p)).await
    }
    /// Plan independent copies of a sheet, or separate a solid skin into sheets. Select a seam cut set and optionally reverse normals or substitute one trimmed face. Document remains unchanged. Pass the reviewed surface_input to inventor_surface on the live part.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_surface_rebuild_plan(
        &self,
        Parameters(p): Parameters<modeling::SurfaceRebuildPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::surface_rebuild_plan(p)?)))
            .await
    }
    /// Map freeform normal-gap midpoints from one trimmed solid face to candidate opposite faces. Reports missing and ambiguous samples. Only a unique, uniform sampled wall can yield a guarded native half-offset via inventor_surface.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_freeform_mid_plan(
        &self,
        Parameters(p): Parameters<modeling::FreeformMidPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::freeform_mid_plan(p)?)))
            .await
    }
    /// Map partial overlaps between one open edge and 1 to 32 candidate edges on other surfaces in 3D. Lists uncovered and ambiguous intervals and ordered edge routes. This is sampled screening. Check inventor_edge_gap before stitching.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_seam_coverage(
        &self,
        Parameters(p): Parameters<modeling::SeamCoverage>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::seam_coverage(p)?)))
            .await
    }
    /// Compute first-order DOF of a spatial network with Bezier or polyline lengths, compound distance formulas, orthogonal projections, rigid point blocks, and plane, cylinder or sphere contacts. Reports independent rows and conflicts at the specified geometry. No document or edits.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_sketch_motion_plan(
        &self,
        Parameters(p): Parameters<modeling::SketchMotionPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::sketch_motion_plan(p)?)))
            .await
    }
    /// Offline mesh design, topology, interference screen and paged vertex, edge and face indices. 1-based. Subdivision uses Catmull-Clark.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_cage_plan(
        &self,
        Parameters(p): Parameters<modeling::MeshPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::mesh_plan(p)?))).await
    }
    /// Save a checked binary STL in mm from an offline cage in a fresh output directory.
    #[tool]
    async fn inventor_cage_stl(
        &self,
        Parameters(p): Parameters<modeling::MeshSave>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::mesh_save(p)?))).await
    }

    /// Sampled wall thickness, draft, curvature, inertia and self-contact for saved IPT or live part. Optional density in kg/m3.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_analyze_body(
        &self,
        Parameters(p): Parameters<modeling::Quality>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::quality(p)?))).await
    }
    /// Slice a live or saved IPT body by a plane. Returns paged mesh segments and centroidal area moments for closed cuts.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_section_body(
        &self,
        Parameters(p): Parameters<modeling::Section>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::section(p)?))).await
    }
    /// Compare IPT bodies in common coordinates by volume and bidirectional sampled deviations.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_compare_bodies(
        &self,
        Parameters(p): Parameters<modeling::CompareBodies>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::compare_bodies(p)?)))
            .await
    }

    /// Find pairs of open planar sketch endpoints within tolerance. Inspect before using close_gap or close_gaps.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_sketch_gaps(
        &self,
        Parameters(p): Parameters<modeling::SketchGaps>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::sketch_gaps(a, p)).await
    }

    /// UV, oriented normal, principal curvatures, radii and draft at a face point or closest point to near_mm. Check parameter_space for spherical carrier fallback when a trimmed face returns inaccurate UV. Saved IPT or live part.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_probe_face(
        &self,
        Parameters(p): Parameters<modeling::FaceProbe>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::probe_face(p)?))).await
    }
    /// Measure bidirectional gap between two trimmed edges or ordered chains of up to 16 edges each. For chains supply first_edge or second_edge as [1,2] or [1,{"target":{"work_surface":3,"body":1},"edge":4}] and set max_error_mm. Check tolerance_status for the whole seam.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_edge_gap(
        &self,
        Parameters(p): Parameters<modeling::EdgeGap>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::edge_gap(p)?))).await
    }

    /// Locate stations by exact native arc length on ordered connected IPT edges. Return points and oriented tangents. Fit path omits duplicate closing point.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_curve_stations(
        &self,
        Parameters(p): Parameters<modeling::Stations>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::curve_stations(p)?)))
            .await
    }

    /// Inspect nested occurrence paths, rotation matrix, translation, iPart status, bounds, missing references and available BOM views. Saved IAM via Apprentice or active assembly.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_tree(
        &self,
        Parameters(p): Parameters<modeling::AssemblyTree>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::assembly_tree(p)?)))
            .await
    }
    /// Inspect a persistent IAM sketch-to-occurrences link by prefix (omit action), or review place, attach, refresh or detach. Place creates grounded prefix-1, prefix-2, etc from a standalone IPT. Attach requires existing matching poses. Use guide with one unconsumed planar sketch, ordered line, arc, elliptical_arc or supported spline indices and stations as in assembly_path_frames. Part X follows the tangent, Z follows the sketch normal. Use place_from_part or attach_from_part with occurrence (exact grounded top-level IPT name) for a separate native part guide. For a nested IPT, use place_from_nested_part or attach_from_nested_part with path (2-32 exact names, root first). Each level must be grounded and rigid. After saving the guide and updating the IAM use refresh, or opt in to assembly_frame_watch. No write in this call.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_frame_link_plan(
        &self,
        Parameters(p): Parameters<modeling::FrameLinkPlan>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_frame_link_plan(a, p))
            .await
    }
    /// Trial a reviewed frame link action on a private sibling IAM. Verify the native link, occurrence poses, unrelated components and references. Reports any interference involving the batch and verifies rollback.
    #[tool]
    async fn inventor_assembly_frame_link_trial(
        &self,
        Parameters(p): Parameters<modeling::FrameLink>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_frame_link_trial(a, p))
            .await
    }
    /// Recheck the frame link fingerprint in an isolated trial then commit to the active IAM in one transaction. Collisions prevent placing, attaching and refreshing. Detach only removes MCP link data. Does not save.
    #[tool]
    async fn inventor_assembly_frame_link(
        &self,
        Parameters(p): Parameters<modeling::FrameLink>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_frame_link(a, p))
            .await
    }
    /// Watch a linked prefix and optionally up to seven additional_groups in the same saved active IAM. Supply each prefix and current record_sha256 from assembly_frame_link_plan. After two stable idle polls, trial all changed groups together on a private copy and check final interference. One transaction or none. Leaves updates unsaved. Stops on conflict or disconnect.
    #[tool]
    async fn inventor_assembly_frame_watch(
        &self,
        Parameters(p): Parameters<modeling::FrameWatch>,
    ) -> CallToolResult {
        if let Err(e) = p.validate() {
            return error(e);
        }
        let watcher = self.frame_watcher.clone();
        let gate = self.busy.clone();
        self.motion_group(move |a| modeling::assembly_frame_watch(a, p, &watcher, gate))
            .await
    }
    /// Inspect the process-local placement watch, revision count and latest event.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_frame_watch_status(&self) -> CallToolResult {
        self.frame_watcher.status().map_or_else(error, json)
    }
    /// Request cancellation by watch_id. Wait until status reports running=false before editing.
    #[tool]
    async fn inventor_assembly_frame_watch_stop(
        &self,
        Parameters(p): Parameters<modeling::StopDesignWatch>,
    ) -> CallToolResult {
        self.frame_watcher.stop(p).map_or_else(error, json)
    }
    /// Plan grounded copies of one saved independent solid IPT at 1-64 explicit station frames. Use the frames array from assembly_path_frames. Maps part X to the tangent, Y to side, Z to normal and the origin to center_mm. Requires a clean, saved, single-state IAM. Returns a fingerprint for trial.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_frame_placement_plan(
        &self,
        Parameters(p): Parameters<modeling::FramePlacementPlan>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_frame_placement_plan(a, p))
            .await
    }
    /// Trial a reviewed batch in a private copy. Verify poses, original occurrences and references, report interference involving new copies, then roll back.
    #[tool]
    async fn inventor_assembly_frame_placement_trial(
        &self,
        Parameters(p): Parameters<modeling::FramePlacement>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_frame_placement_trial(a, p))
            .await
    }
    /// Recheck the batch by isolated trial, then place grounded occurrences in one transaction. Interference blocks the batch. Uses fixed poses without automatic guide updates. Does not save.
    #[tool]
    async fn inventor_assembly_frame_placement(
        &self,
        Parameters(p): Parameters<modeling::FramePlacement>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_frame_placement(a, p))
            .await
    }
    /// Inspect the active assembly by exact root-to-leaf path. Read selected pose, native degrees of freedom, assembly-frame directions, subassembly flexibility, model states and scoped interference. Optional change returns a fingerprint for a transactional trial. Translation deltas and rotation axes are in root assembly coordinates. Samples are discrete, not a swept clearance guarantee.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_motion_plan(
        &self,
        Parameters(p): Parameters<modeling::MotionPlan>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::assembly_motion_plan(a, p))
            .await
    }
    /// Try a reviewed IAM move, flexibility or model state change, measure actual poses, freedom and interfering leaf pairs, then abort and verify restoration. A collision is reported in trial and blocks apply. Use the same path, change and fingerprint as the plan.
    #[tool]
    async fn inventor_assembly_motion_trial(
        &self,
        Parameters(p): Parameters<modeling::MotionEdit>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::assembly_motion_trial(a, p))
            .await
    }
    /// Commit a reviewed assembly motion after a successful trial. Blocks on interference at any requested sample, solver deviation or unrelated occurrence change. Does not save, change source files or bypass constraints.
    #[tool]
    async fn inventor_assembly_motion(
        &self,
        Parameters(p): Parameters<modeling::MotionEdit>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::assembly_motion(a, p)).await
    }
    /// Review independent nested model-state and flexibility changes in a clean saved IAM. Supply exact paths from assembly_tree. Lists the owning assemblies to copy and a fingerprint for trial or export. No parent state preset needed.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_branch_plan(
        &self,
        Parameters(p): Parameters<modeling::BranchPlan>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_branch_plan(a, p))
            .await
    }
    /// Build the reviewed branch package in a disposable directory, reopen the IAM to verify isolation, then discard the package. Checks source hashes and undo history.
    #[tool]
    async fn inventor_assembly_branch_trial(
        &self,
        Parameters(p): Parameters<modeling::BranchEdit>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_branch_trial(a, p))
            .await
    }
    /// Export the reviewed changes as an independent nested IAM package under INVENTOR_MCP_OUTPUT. Replaces only private parent occurrences, preserves sibling placements and original documents. Requires the branch plan fingerprint.
    #[tool]
    async fn inventor_assembly_branch_export(
        &self,
        Parameters(p): Parameters<modeling::BranchEdit>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_branch_export(a, p))
            .await
    }
    /// Read the active saved IAM's resolved files, native occurrence keys, model states, flexibility and suppression. Compare with identity_sha256 from assembly_branch_export after reopening.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_branch_audit(
        &self,
        Parameters(p): Parameters<modeling::BranchAudit>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_branch_audit(a, p))
            .await
    }
    /// Review 1 to 16 synchronized occurrence moves or nested model-state changes in one IAM. Use exact paths from assembly_tree and assembly-frame mm and degrees. Independent tracks share 1 to 32 samples. State routes select an existing top-level state, then verify the requested nested state. No direct edits to shared subassemblies.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_motion_group_plan(
        &self,
        Parameters(p): Parameters<modeling::GroupPlan>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_motion_group_plan(a, p))
            .await
    }
    /// Trial a fingerprinted assembly motion group, inspect simultaneous solved poses and interference at each sample, then verify rollback. Discrete checks do not guarantee clearance between samples.
    #[tool]
    async fn inventor_assembly_motion_group_trial(
        &self,
        Parameters(p): Parameters<modeling::GroupEdit>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_motion_group_trial(a, p))
            .await
    }
    /// Apply the reviewed synchronized group in one IAM transaction after trial. Rejects configuration or sample interference, wrong nested states, unexpected movement or stale input. No save.
    #[tool]
    async fn inventor_assembly_motion_group(
        &self,
        Parameters(p): Parameters<modeling::GroupEdit>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_motion_group(a, p))
            .await
    }
    /// Read the enabled native BOM view of a saved IAM or active assembly without modifying view settings.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_read_bom(
        &self,
        Parameters(p): Parameters<modeling::ReadBom>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::read_bom(p)?))).await
    }
    /// Export an already enabled native BOM view from a saved IAM or active assembly to a fresh XLSX. No Inventor edits.
    #[tool]
    async fn inventor_save_bom(
        &self,
        Parameters(p): Parameters<modeling::SaveBom>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::save_bom(p)?))).await
    }

    /// Compute shared, added and removed solid volumes at common XYZ. Closed IPT meshes via Apprentice by default, or Inventor transient Boolean on two visible parts with native=true.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_volume_difference(
        &self,
        Parameters(p): Parameters<modeling::VolumeDifference>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::volume_difference(p)?)))
            .await
    }

    /// Resolve convex or concave fillet rules on a saved IPT or active part. Compare an optional previous baseline, check conflicts, exclusions and radius groups. Only a live eligible plan yields a fingerprint. Diagnostics adds support and clearance screening.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_rule_fillet_plan(
        &self,
        Parameters(p): Parameters<modeling::RulePlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::rule_fillet_plan(p)?)))
            .await
    }
    /// Trial an active rule_fillet_plan in an aborted document transaction. Supply the exact rule, geometry_version and fingerprint.
    #[tool]
    async fn inventor_rule_fillet_trial(
        &self,
        Parameters(p): Parameters<modeling::RuleTrial>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::rule_fillet_trial(a, p)).await
    }
    /// Create a managed native fillet using the live plan's rule and fingerprint. Recipe steps on new parts require expected_edges instead. Filtered rules are re-evaluated explicitly.
    #[tool]
    async fn inventor_rule_fillet(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::RuleInput>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::RuleFillet)))
            .await
    }
    /// Read the rule and last selection stored on an MCP fillet in the active part. native_sets reports current Inventor radius and all-convex, all-concave or explicit selection when readable.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_rule_fillet_saved(
        &self,
        Parameters(p): Parameters<modeling::RuleStored>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::rule_fillet_saved(a, p)).await
    }
    /// Temporarily remove the terminal MCP fillet, reselect on upstream geometry, try its replacement and verify rollback. Returns changes and a replacement fingerprint when successful.
    #[tool]
    async fn inventor_rule_fillet_review(
        &self,
        Parameters(p): Parameters<modeling::RuleRefresh>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::rule_fillet_review(a, p)).await
    }
    /// Replace the terminal managed fillet in an active IPT with the same review request and top-level fingerprint. New feature identity can invalidate external references. Does not save.
    #[tool]
    async fn inventor_rule_fillet_replace(
        &self,
        Parameters(p): Parameters<modeling::RuleReplace>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::rule_fillet_replace(a, p)).await
    }
    /// Screen a round blend on a saved IPT or active part. Inspect tangent propagation, trimmed straight-edge ends, variable-radius control values, holes, partial arcs and full rims, sphere and ring torus contact with other selected edges, competing setbacks and per-edge overrides at each vertex. For spline and elliptical intersections inspect sampled_edges, contact_warnings and contact_uncertain. Check contact_collapsed for inward offset singularities. Inspect carrier_uv and projection_shift_mm for B-spline contacts. Set check_clearance for seven rolling-ball checks against this solid at both control extrema. Inspect clearance.intrusion_edges and incomplete_edges separately. Inspect trim_brackets for boundary_contact or boundary_error. Samples cannot certify a group limit.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_blend_screen(
        &self,
        Parameters(p): Parameters<modeling::BlendScreen>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::blend_screen(p)?))).await
    }
    /// Try a round blend in aborted editor transactions. Optional proportional scales and isolation of setbacks, tangent propagation and individual radius groups. Never commits.
    #[tool]
    async fn inventor_blend_probe(
        &self,
        Parameters(p): Parameters<modeling::BlendProbe>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::blend_probe(a, p)).await
    }
    /// Screen equal-radius fillets on straight edges, circular arcs and rims for planar, cylindrical, conical, spherical or ring torus contact. Check curved strip ends, mixed rolling/linear contact, tangent transitions and unchecked peer pairs. Saved IPT or active part. Spline, elliptical and other nonplanar intersections have sampled_edges, contact_warnings and contact_uncertain. Check contact_collapsed for inward offset singularities. B-spline contacts include carrier_uv and projection_shift_mm. Set check_clearance to check each ball against this solid. Inspect clearance.intrusion_edges and incomplete_edges separately. Check trim_brackets for boundary_contact or boundary_error independently of bisection stops. Sampled edges stay unresolved for a whole-edge limit.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_fillet_screen(
        &self,
        Parameters(p): Parameters<modeling::FilletScreen>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::fillet_screen(p)?)))
            .await
    }
    /// Try temporary constant-radius fillets on the active part and abort each trial. Requires idle editor. Can isolate edges and bracket an accepted radius. Never commits a fillet.
    #[tool]
    async fn inventor_fillet_probe(
        &self,
        Parameters(p): Parameters<modeling::FilletProbe>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::fillet_probe(a, p)).await
    }
    /// Preview removing a picked span from a line, circle, ellipse or circular/elliptical arc at finite crossings offline. Use kind=ellipse with optional arc. Exact on-curve pick in mm. Reuse the input as expected in trim_span.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_trim_plan(
        &self,
        Parameters(p): Parameters<modeling::TrimPlan>,
    ) -> CallToolResult {
        match modeling::trim_plan(p) {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Trial an associative trim_span edit in an idle part and verify rollback. For commit use modify_sketch with edit.action=trim_span and the same edit fields.
    #[tool]
    async fn inventor_probe_trim(
        &self,
        Parameters(p): Parameters<modeling::TrimProbe>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::probe_trim(a, p)).await
    }
    /// Preview a line or arc trim, extension or split in mm without Inventor. Use explicit geometry and a point, distance or intersection. Supports elliptical boundaries and up to four crossings ranked nearest first.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_endpoint_plan(
        &self,
        Parameters(p): Parameters<modeling::EndpointPlan>,
    ) -> CallToolResult {
        match modeling::endpoint_plan(p) {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Try an endpoint edit in an active part, abort the transaction and check the restored sketch. Reuse edit with action adjust_endpoint in modify_sketch to commit.
    #[tool]
    async fn inventor_probe_endpoint(
        &self,
        Parameters(p): Parameters<modeling::EndpointProbe>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::probe_endpoint(a, p)).await
    }
    /// List linked fixed splines in the active part. Use each selection in spline_sync_review or watch_spline_links.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_spline_links(&self, Parameters(p): Parameters<Target>) -> CallToolResult {
        self.cad(move |a| modeling::spline_links(a, p)).await
    }
    /// Trial optional parameter assignments and synchronize 1-32 selected spline links in one transaction. Abort and verify rollback.
    #[tool]
    async fn inventor_spline_sync_review(
        &self,
        Parameters(p): Parameters<modeling::LinkSync>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::spline_sync_review(a, p)).await
    }
    /// Commit the reviewed parameter and spline batch with its fingerprint. Reject changed inputs or a different result. No save.
    #[tool]
    async fn inventor_spline_sync_apply(
        &self,
        Parameters(p): Parameters<modeling::LinkSyncApply>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::spline_sync_apply(a, p)).await
    }
    /// Automatically refresh selected in-sync links after two stable idle polls, within free endpoint limits. Stops on conflict or shutdown. Changes the active part without saving.
    #[tool]
    async fn inventor_watch_spline_links(
        &self,
        Parameters(p): Parameters<modeling::LinkWatch>,
    ) -> CallToolResult {
        let watcher = self.spline_watcher.clone();
        let gate = self.busy.clone();
        self.cad(move |a| modeling::watch_spline_links(a, p, &watcher, gate))
            .await
    }
    /// Inspect the process-local spline watch, revision count and latest event.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_spline_watch_status(&self) -> CallToolResult {
        self.spline_watcher.status().map_or_else(error, json)
    }
    /// Stop automatic spline updates by watch_id. Check status until the worker exits.
    #[tool]
    async fn inventor_stop_spline_watch(
        &self,
        Parameters(p): Parameters<modeling::StopDesignWatch>,
    ) -> CallToolResult {
        self.spline_watcher.stop(p).map_or_else(error, json)
    }
    /// Read a linked fixed segment, its saved rule and source identity. Reports missing input, changed source topology or edited output. Use a fixed spline index.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_spline_link_status(
        &self,
        Parameters(p): Parameters<modeling::ReadNurbs>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::spline_link_status(a, p)).await
    }
    /// Trial-create or refresh a linked fixed segment of a control or fixed spline in the same sketch. Verify rollback. Use inspect_control_spline or inspect_nurbs fingerprint to create. Use watch_spline_links for opt-in refresh.
    #[tool]
    async fn inventor_spline_link_review(
        &self,
        Parameters(p): Parameters<modeling::LinkReview>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::spline_link_review(a, p)).await
    }
    /// Commit a reviewed segment using the original review request and returned fingerprint. Refresh preserves the output identity and checks endpoints and source. No automatic save.
    #[tool]
    async fn inventor_spline_link_apply(
        &self,
        Parameters(p): Parameters<modeling::LinkApply>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::spline_link_apply(a, p)).await
    }
    /// Integrate area, centroid, perimeter and extrusion volume of ordered closed planar NURBS loops. First loop outer, others holes. Returns a knot-split build_model recipe. No document needed.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_nurbs_section(
        &self,
        Parameters(p): Parameters<modeling::NurbsSection>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::nurbs_section(p)?)))
            .await
    }
    /// Extract a planar or spatial clamped NURBS from a control or fixed spline basis. Supply rule.range as two fractions by parameter or arc length, decreasing to cross a closed seam. Optional edits affect the copy before trimming.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_spline_segment_plan(
        &self,
        Parameters(p): Parameters<modeling::SegmentPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::spline_segment_plan(p)?)))
            .await
    }
    /// Preview ordered pole, weight and knot changes, shape-preserving insertion or bounded removal of interior knots on a planar or spatial NURBS. No document needed. Use the same request as change in edit_nurbs.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_refine_nurbs(
        &self,
        Parameters(p): Parameters<modeling::NurbsChange>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::refine_nurbs(p)?))).await
    }
    /// Inspect a planar or spatial NURBS with Apprentice, including native arc length, samples, closure and a de Boor cross-check. Periodic inputs describe one cycle.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_nurbs_plan(
        &self,
        Parameters(p): Parameters<modeling::NurbsPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::nurbs_plan(p)?))).await
    }
    /// Preview an arc, elliptical_arc, ellipse or NURBS and split at fractions of arc length. Requires Apprentice; no document needed.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_curve_plan(
        &self,
        Parameters(p): Parameters<modeling::CurvePlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::curve_plan(p)?))).await
    }
    /// Read exact line, circular, elliptical or B-spline edge geometry including knots, poles, weights and parameter direction. Live or saved IPT.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_edge_curve(
        &self,
        Parameters(p): Parameters<modeling::EdgeCurve>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::edge_curve(p)?))).await
    }
    /// Intersect an active part body with a plane using Inventor TransientBRep. Native curves grouped by wire, with paged edge data. No model edits.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_section_curves(
        &self,
        Parameters(p): Parameters<modeling::SectionCurves>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::section_curves(a, p)).await
    }

    /// Create a new blank metric IPT for interactive feature creation. Does not save.
    #[tool]
    async fn inventor_new_part(&self) -> CallToolResult {
        self.cad(|a| cad::summary(&cad::new_doc(a, cad::PART)?))
            .await
    }
    /// Copy or resize a single-radius fillet, equal-distance chamfer or untapped hole in an independent IPT. Supply geometry_version and an exact feature name. For copies specify new target edges or a plane with new hole center coordinates. Preview on a private copy first. Commit requires the reviewed fingerprint and does not save.
    #[tool]
    async fn inventor_copy_feature(
        &self,
        Parameters(p): Parameters<modeling::CopyFeature>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::copy_feature(a, p)).await
    }
    /// Reconnect moved IPT sources for associative sketch projections in a closed IAM. Supply trusted candidate files. Preview matches internal file identities and checks native edge bindings in an isolated assembly. Export a verified independent package with the reviewed fingerprint. Never writes to the originals.
    #[tool]
    async fn inventor_repair_projection(
        &self,
        Parameters(p): Parameters<modeling::ProjectionRepair>,
    ) -> CallToolResult {
        if let Err(e) = self.no_automatic_edits() {
            return error(e);
        }
        self.cad(move |a| modeling::repair_projection(a, p)).await
    }
    /// Trace active-part dependencies, consumed selections and derived sources. Supply an exact root collection and name. Inspect indirect routes, unresolved links and truncation flags. Set browser_paths for model-browser cross-checks. Set consumed_inputs=true on a saved clean IPT to recover selections at earlier model states on a temporary copy. Ownership does not imply dependency.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_part_impact(
        &self,
        Parameters(p): Parameters<modeling::PartImpact>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::part_impact(a, p)).await
    }
    /// Offline producer/consumer paths around a 1-based recipe step. Includes named references and in-place edits. Numeric topology requires native inspection.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_recipe_impact(
        &self,
        Parameters(p): Parameters<modeling::RecipeImpact>,
    ) -> CallToolResult {
        match modeling::recipe_impact(p) {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Offline validation of inventor_build_model input. Checks sizes, indices, dependencies and step order. No CAD changes.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_validate_model(
        &self,
        Parameters(p): Parameters<modeling::Recipe>,
    ) -> CallToolResult {
        match modeling::Job::parse(p).and_then(|j| j.check()) {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Execute up to 128 typed modeling steps in one transaction. Omit document_id for a new part. Each step contains op (tool suffix) and input.
    #[tool]
    async fn inventor_build_model(
        &self,
        Parameters(p): Parameters<modeling::Recipe>,
    ) -> CallToolResult {
        self.model(modeling::Job::parse(p)).await
    }
    /// List native bodies, features, sketches, work planes, axes and points with geometry version.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_part_tree(
        &self,
        Parameters(p): Parameters<modeling::Tree>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::tree(a, p)).await
    }
    /// Read paged face or edge geometry, areas, points and indices for a specific body.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_geometry(
        &self,
        Parameters(p): Parameters<modeling::Geometry>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::geometry(a, p)).await
    }
    /// Inspect a planar sketch frame, constraints, entity indices and geometry.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_sketch_info(
        &self,
        Parameters(p): Parameters<modeling::SketchInfo>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::sketch_info(a, p)).await
    }
    /// Measure minimum distance or angle between selected faces, edges, work points, axes or planes.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_measure(
        &self,
        Parameters(p): Parameters<modeling::Measure>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::measure(a, p)).await
    }
    /// Read physical properties of the active part or assembly in kg, mm, mm2 and mm3.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_mass_properties(&self, Parameters(p): Parameters<Target>) -> CallToolResult {
        self.cad(move |a| modeling::mass(a, p)).await
    }
    /// List material assets from this part or an installed material library.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_materials(
        &self,
        Parameters(p): Parameters<modeling::Materials>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::materials(a, p)).await
    }
    /// Preview the plane through an axis and a point in mm. Returns the projection, distance, local frame and plane constant. Does not need Inventor.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_axis_plane_plan(
        &self,
        Parameters(p): Parameters<modeling::AxisPlanePlan>,
    ) -> CallToolResult {
        match modeling::axis_plane_plan(p) {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Create or redefine a work plane, point, axis or three-point UCS. Choose derived to use associative references. Plane aliases XY/XZ/YZ, axes X/Y/Z. Redefining plane_through_axis_point uses a hidden parallel construction axis.
    #[tool]
    async fn inventor_work_geometry(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Work>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Work)))
            .await
    }
    /// Read the active part's indexed planar sketch and local freedom including linked elliptical trims, control and fit splines with optional tangent handles. Optionally request dimension_strategy angular. Inspect suggestions and fingerprint before completing the sketch.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_inspect_freedom(
        &self,
        Parameters(p): Parameters<modeling::ReadFreedom>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::read_freedom(a, p)).await
    }
    /// Apply the exact automatic constraints reviewed in inventor_inspect_freedom. Reuse the same dimension_strategy. Rolls back if solver status or geometry checks fail.
    #[tool]
    async fn inventor_complete_freedom(
        &self,
        Parameters(p): Parameters<modeling::CompleteFreedom>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::complete_freedom(a, p)).await
    }
    /// Preview a normal mid-surface offset on opposed plane, cylinder, cone, sphere or torus faces. Uses a point on the first trim. Active part or saved IPT via Apprentice.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_mid_surface_plan(
        &self,
        Parameters(p): Parameters<modeling::MidSurfacePlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::mid_surface_plan(p)?)))
            .await
    }
    /// Inspect an indexed 3D network offline. Find open ends, gaps, branches, ordered paths, corners, cusps and tangent/curvature continuity. Fit spline joints report unknown tangency offline. Preview explicit [keep, remove] endpoint merges and optional independent tangent constraints. Reuse the returned network in constrained_path.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_spatial_joints(
        &self,
        Parameters(p): Parameters<modeling::SpatialJoints>,
    ) -> CallToolResult {
        match p.plan() {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Read an existing 3D sketch and preview in-place gap repair, preserved dimensions, direct dependents, feature health and independent tangencies. Start without merge_points to locate gaps. Resubmit selected [keep, remove] pairs for a fingerprint.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_spatial_repair_plan(
        &self,
        Parameters(p): Parameters<modeling::SpatialRepair>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::spatial_repair_plan(a, p)).await
    }
    /// Repair an existing 3D sketch using the exact request and fingerprint from inventor_spatial_repair_plan. Default trial rolls back and verifies restoration. Set commit=true to keep the verified edit. Refresh indices afterward.
    #[tool]
    async fn inventor_repair_spatial_path(
        &self,
        Parameters(p): Parameters<modeling::ApplySpatialRepair>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::repair_spatial_path(a, p)).await
    }
    /// Offline 3D sketch mobility for indexed points, lines, circles, arcs, linked or free spatial ellipses, elliptical arcs, open/closed control and fit splines. Includes tangent handle direction and weight mobility, polygon edge and chord mobility, rank, movable coordinates and independent constraints at current positions.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_spatial_dof(
        &self,
        Parameters(p): Parameters<modeling::SpatialNetwork>,
    ) -> CallToolResult {
        match p.analyze() {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Create an indexed 3D sketch of points, lines, arcs, circles, spatial ellipses and elliptical arcs (each creates a hidden plane and source sketch) and open/closed control or fit splines with shared points, tangent handles, geometric constraints and named dimensions. Optional automatic completion with native verification.
    #[tool]
    async fn inventor_constrained_path(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::ConstrainedPath>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(
            p,
            modeling::Step::ConstrainedPath,
        )))
        .await
    }
    /// Inspect native 3D sketch points, lines, circles, arcs, ellipses, control and fit splines with optional tangent handles, driving dimensions, mobility and fingerprint before completion. Unsupported entities stop analysis.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_inspect_spatial_freedom(
        &self,
        Parameters(p): Parameters<modeling::ReadSpatial>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::inspect_spatial(a, p)).await
    }
    /// Apply only the reviewed suggestions to the existing 3D sketch. Requires a fresh fingerprint from inventor_inspect_spatial_freedom.
    #[tool]
    async fn inventor_complete_spatial_freedom(
        &self,
        Parameters(p): Parameters<modeling::CompleteSpatial>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::complete_spatial(a, p)).await
    }
    /// Offline local sketch freedom, measured driving dimensions, dependencies and suggestions. Reports tangent handle direction and weight mobility, open/closed control polygon and fit chord mobility, ellipse axes, foci, radii, retained arc links (paired linked_ellipse_radius and parallel ellipse_axes), elliptical arc length, segment area, half-length point, orientation guides, arc sweeps, midpoints, lengths, tangent contacts and shared endpoints. Supports angular and offset dimensions, symmetry and collinearity. Use dimension_strategy angular to prefer angles between adjacent lines. Uses 1-based indexed geometry in mm. No solver or document changes.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_sketch_dof(
        &self,
        Parameters(p): Parameters<modeling::SketchNetwork>,
    ) -> CallToolResult {
        match p.analyze() {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Create an indexed planar sketch with open/closed control and fit splines with optional tangent handles, full ellipses and elliptical arcs, shared endpoint tangencies, radii and direction constraints, arc lengths, midpoints, line/arc/circle tangencies, symmetry, angular, offset, diameter and other constraints. Optional automatic driving dimensions and geometric constraints. Requires Inventor confirmation when auto_complete is true.
    #[tool]
    async fn inventor_constrained_sketch(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::ConstrainedSketch>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Constrained)))
            .await
    }
    /// Create a named 2D sketch on a plane or planar face. Local coordinates in mm. Lines and arcs share endpoints. project_cut creates linked section curves.
    #[tool]
    async fn inventor_sketch(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Sketch>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Sketch)))
            .await
    }
    /// Create a named spatial polyline, spline or three-point arc for a sweep.
    #[tool]
    async fn inventor_path_3d(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Path3>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Path3)))
            .await
    }
    /// Apply a geometric or driving dimensional constraint using sketch_info indices.
    #[tool]
    async fn inventor_sketch_constraint(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Constraint>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Constraint)))
            .await
    }
    /// Extrude a named sketch by distance, through all or to a work plane. Optional taper and opposite distance.
    #[tool]
    async fn inventor_extrude(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Extrude>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Extrude)))
            .await
    }
    /// Offline polygon revolution in any axial frame. Reports both cap loops, volume, center of mass and exact bounds before Boolean operations.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_sector_plan(
        &self,
        Parameters(p): Parameters<modeling::SectorPlan>,
    ) -> CallToolResult {
        match modeling::sector_plan(p) {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Create one angular revolution with a parameter-driven start work plane. Two independent user angles, one new oriented sketch (local X axial, Y radial). Use revolution_plan to edit. Native IsTwoDirectional remains false.
    #[tool]
    async fn inventor_sector_revolve(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::SectorRevolve>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::SectorRevolve)))
            .await
    }
    /// Revolve a sketch around an origin or named axis.
    #[tool]
    async fn inventor_revolve(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Revolve>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Revolve)))
            .await
    }
    /// Loft through two or more ordered sketches, optionally as a surface.
    #[tool]
    async fn inventor_loft(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Loft>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Loft)))
            .await
    }
    /// Sweep a profile along a 3D path. Specify ordered segments on the path and optional guide rail. Use sketch for cross-sketch unguided paths. For guided sweeps, join each multi-sketch spline chain first. Taper and twist require an unguided sweep.
    #[tool]
    async fn inventor_sweep(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Sweep>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Sweep)))
            .await
    }
    /// Create a helix or flat spiral with a profile and a named axis.
    #[tool]
    async fn inventor_coil(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Coil>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Coil)))
            .await
    }
    /// Create drilled, counterbored, spotface, countersunk or tapped holes from sketch points. Omit depth for through all.
    #[tool]
    async fn inventor_hole(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Hole>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Hole)))
            .await
    }
    /// Apply standard internal or external threads to a cylindrical face at a local boundary edge.
    #[tool]
    async fn inventor_thread(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Thread>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Thread)))
            .await
    }
    /// Create a native rib or web from an open sketch.
    #[tool]
    async fn inventor_rib(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Rib>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Rib)))
            .await
    }
    /// Offline circular bend dimensions, chord and sagitta in mm. Does not predict stock deformation or neutral axis.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_bend_plan(
        &self,
        Parameters(p): Parameters<modeling::BendPlan>,
    ) -> CallToolResult {
        match modeling::bend_plan(p) {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Read the active mark style, available document mark styles, depths and layer names.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_mark_styles(
        &self,
        Parameters(p): Parameters<modeling::MarkStyles>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::mark_styles(a, p)).await
    }
    /// Plan a cylindrical_grill, circular_rest, parametric boss (through or flat-bottom blind bore), grille (grid or mixed circular and polygonal openings with optional rounded frame), tongue or socket (square, chamfered or rounded corners), two-level rectangular or polygonal support with independent drafts, hook or keeper without Inventor. Includes named parameters, analytic volume, fit data, numeric snapshot and parametric_job.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_plastic_plan(
        &self,
        Parameters(p): Parameters<modeling::Plastic>,
    ) -> CallToolResult {
        match modeling::plastic_plan(p) {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Screen snap-fit insertion at up to 64 prescribed keeper offsets and downward shoulder displacements. Returns a bent profile on request and estimated geometric overlap with each keeper bar. For a single-corner contact estimate, pass contact with offset_mm and optional youngs_modulus_mpa. To include sliding friction set contact.sliding with coefficient and keeper_direction (positive_x or negative_x). Check whether the contact is resolved. It uses a free shoulder rotation and a rigid tooth. Prescribed displacements in positions do not define a reaction force.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_snap_fit_check(
        &self,
        Parameters(p): Parameters<modeling::SnapCheck>,
    ) -> CallToolResult {
        match modeling::snap_fit_check(p) {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Screen continuous linear segments through 2..2048 ordered snap-fit positions. Returns a positive estimated clearance bound, a sampled interference, or an unresolved interval. With exactly two positions and auto_route.max_deflection_mm, search for an offset-monotone path within the deflection limit and check every returned segment. Supply auto_route.offset_limits_mm to allow reversible travel within a specified range. Set auto_route.check_barrier to check for a completely blocked section. Unresolved search alone does not prove impossibility. No contact force analysis or document edits.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_snap_fit_path(
        &self,
        Parameters(p): Parameters<modeling::SnapPath>,
    ) -> CallToolResult {
        match tokio::task::spawn_blocking(move || modeling::snap_fit_path(p)).await {
            Ok(Ok(v)) => json(v),
            Ok(Err(e)) => error(e),
            Err(e) => error(e),
        }
    }
    /// Render the plastic design offline. Set pair_gap_mm to zero for assembled lips or snap fits, or a positive display separation. Does not edit a document.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_plastic_view(
        &self,
        Parameters(p): Parameters<modeling::PlasticView>,
    ) -> CallToolResult {
        self.sta(move || {
            let (info, png) = modeling::plastic_view(p)?;
            Ok(CallToolResult::success(vec![
                ContentBlock::text(info.to_string()),
                ContentBlock::image(STANDARD.encode(png), "image/png"),
            ]))
        })
        .await
    }
    /// Build one parametric plastic part with native sketches and extrusions. Supply input from plastic_plan. Omit document_id for a new part, or use a blank standard IPT.
    #[tool]
    async fn inventor_plastic(
        &self,
        Parameters(p): Parameters<modeling::PlasticBuild>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::plastic(p))).await
    }
    /// Offline resize plan for matching plastic designs. Compare changed parameters, fit metrics and volume. Counts and feature topology must be unchanged.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_plastic_resize_plan(
        &self,
        Parameters(p): Parameters<modeling::PlasticChange>,
    ) -> CallToolResult {
        match modeling::plastic_resize_plan(p) {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Resize an isolated inventor_plastic part in a transaction. Supply the original spec, replacement spec and current geometry_version. Verifies drivers, sketches, body extents and volume.
    #[tool]
    async fn inventor_plastic_resize(
        &self,
        Parameters(p): Parameters<modeling::PlasticResize>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::plastic_resize(a, p)).await
    }
    /// Bend a solid body using a sketch line and two driving arc dimensions. Use bend_plan for offline arc geometry.
    #[tool]
    async fn inventor_bend_part(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::BendPart>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::BendPart)))
            .await
    }
    /// Create native 2023 mark geometry sets from planar sketch curves or text boxes. Omit style for the active document style.
    #[tool]
    async fn inventor_mark(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::MarkPart>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::MarkPart)))
            .await
    }
    /// Project a 1-based sketch image onto a face or wrap it on a tangent face. Adjacent faces are included by default.
    #[tool]
    async fn inventor_decal(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::PartDecal>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::PartDecal)))
            .await
    }
    /// Create a mold core and cavity from part and workpiece solids, open runoff surfaces, pull direction and optional patches and inserts.
    #[tool]
    async fn inventor_core_cavity(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::CoreCavity>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::CoreCavity)))
            .await
    }
    /// Group an explicit ordered range of adjacent browser elements into an MCP-owned native client feature. Additional inputs may be 2D or 3D sketches.
    #[tool]
    async fn inventor_client_feature(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Composite>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Composite)))
            .await
    }
    /// Offline ordered membership plan for an MCP-owned client feature. Detach or add only at the ends. Check the fingerprint and exact orders before editing.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_client_feature_plan(
        &self,
        Parameters(p): Parameters<modeling::CompositeChange>,
    ) -> CallToolResult {
        match modeling::client_feature_plan(&p) {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Verify ownership, element identities, order and external inputs of an MCP client feature on an active part. Returns the current geometry version and browser flags.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_client_feature_check(
        &self,
        Parameters(p): Parameters<modeling::CompositeCheck>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::client_feature_check(a, p))
            .await
    }
    /// Experimental IPT regrouping. Check owner, members, external inputs and geometry. Requires adjacent nodes and the reviewed plan fingerprint.
    #[tool]
    async fn inventor_client_feature_edit(
        &self,
        Parameters(p): Parameters<modeling::CompositeEdit>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::client_feature_edit(a, p)).await
    }
    /// Emboss or engrave a planar sketch profile.
    #[tool]
    async fn inventor_emboss(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Emboss>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Emboss)))
            .await
    }
    /// Pattern named features in one or two axis directions. Counts include the seed.
    #[tool]
    async fn inventor_rectangular_pattern(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Grid>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Grid)))
            .await
    }
    /// Distribute named features around an axis, using a total angle including 360 degrees.
    #[tool]
    async fn inventor_circular_pattern(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Polar>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Polar)))
            .await
    }
    /// Mirror named features across an origin or named plane.
    #[tool]
    async fn inventor_mirror(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Mirror>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Mirror)))
            .await
    }
    /// Hollow a part with a uniform wall. Specify opening face indices or [] for a closed shell.
    #[tool]
    async fn inventor_shell(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Shell>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Shell)))
            .await
    }
    /// Apply draft to faces using a fixed work plane.
    #[tool]
    async fn inventor_draft(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Draft>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Draft)))
            .await
    }
    /// Thicken or offset faces by a distance.
    #[tool]
    async fn inventor_thicken(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Thicken>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Thicken)))
            .await
    }
    /// Create a surface patch bounded by a closed planar sketch.
    #[tool]
    async fn inventor_boundary_patch(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Patch>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Patch)))
            .await
    }
    /// Split a body with a work plane, keeping both halves.
    #[tool]
    async fn inventor_split_body(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Split>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Split)))
            .await
    }
    /// Boolean union, difference or intersection of named body indices.
    #[tool]
    async fn inventor_combine(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Combine>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Combine)))
            .await
    }
    /// Rotate selected bodies about an axis, then translate them in XYZ.
    #[tool]
    async fn inventor_move_bodies(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Move>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Move)))
            .await
    }
    /// Apply a chamfer or fillet to selected edges on a specified body.
    #[tool]
    async fn inventor_finish_edges(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Finish>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Finish)))
            .await
    }
    /// Move, rotate, copy, offset, pattern, block, fillet, chamfer, trim_span with associative retained lines, circular/elliptical arcs and construction driver, trim/extend/split endpoints with constraint checks, close gaps, ground or calibrate sketch geometry. Refresh indices after edits.
    #[tool]
    async fn inventor_modify_sketch(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::SketchEdit>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::SketchEdit)))
            .await
    }
    /// Create or append to a 3D sketch with a helix, NURBS, circle, equation, open or closed control spline, intersection, on-face or projected curves, or included geometry.
    #[tool]
    async fn inventor_spatial_curve(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::SpaceCurve>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::SpaceCurve)))
            .await
    }
    /// Add a geometric or dimensional constraint to a 3D sketch. Entity indices are per kind.
    #[tool]
    async fn inventor_spatial_constraint(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::SpaceConstraint>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(
            p,
            modeling::Step::SpaceConstraint,
        )))
        .await
    }
    /// Preview sweet or smooth fit spline handles with Apprentice. For length_mm on active 3D handles include handle_lengths_mm from inspect_fit_spline. Weight is estimated from measured full endpoint span. Probe the live spline to verify actual length and deviation.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_fit_handle_plan(
        &self,
        Parameters(p): Parameters<modeling::FitHandlePlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::fit_handle_plan(p)?)))
            .await
    }
    /// Try tangent handle changes on an inspected spline and verify rollback. Supply its fingerprint. length_mm sets the full span of an active 3D handle using weight. add_reference also creates a reference-only distance in the trial.
    #[tool]
    async fn inventor_probe_fit_handles(
        &self,
        Parameters(p): Parameters<modeling::ProbeFitHandles>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::probe_fit_handles(a, p)).await
    }
    /// Edit sweet or smooth fit spline tangent handles, preserving fit points and enforcing a deviation limit. For active 3D handles use length_mm instead of weight. Optional add_reference creates a new reference dimension between handle endpoints. Existing reference distances update with the geometry.
    #[tool]
    async fn inventor_edit_fit_handles(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::FitHandleEdit>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::FitHandles)))
            .await
    }
    /// Preview in-place insertion of fit points along a planar or spatial fit spline. Stations refer to the unedited curve. No document needed.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_fit_insert_plan(
        &self,
        Parameters(p): Parameters<modeling::FitInsertPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::fit_insert_plan(p)?)))
            .await
    }
    /// Try insert_fit_points and verify rollback. Requires the fingerprint from inspect_fit_spline.
    #[tool]
    async fn inventor_probe_fit_insert(
        &self,
        Parameters(p): Parameters<modeling::ProbeFitInsert>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::probe_fit_insert(a, p)).await
    }
    /// Insert native fit points in the original spline, preserving existing point identities. Reject excessive refitting error.
    #[tool]
    async fn inventor_insert_fit_points(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::FitInsert>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::FitInsert)))
            .await
    }
    /// Preview a planar or spatial fit spline split or trim with Apprentice. Open: cut at interior fit points. Closed: choose two or more fit points. Reports refitting error bounds and turn angles. No document needed.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_fit_split_plan(
        &self,
        Parameters(p): Parameters<modeling::FitSplitPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::fit_split_plan(p)?)))
            .await
    }
    /// Inspect an open or closed fit spline by 1-based spline index for split or trim. Use source for fit_split_plan and fingerprint for probe_fit_split. Active 3D handles include measured handle_spans and handle_lengths_mm for fit_handle_plan.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_inspect_fit_spline(
        &self,
        Parameters(p): Parameters<modeling::ReadFitSpline>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::inspect_fit_spline(a, p)).await
    }
    /// Trial split_fit_spline, abort and verify restoration. Use an idle part and a fresh inspect_fit_spline fingerprint.
    #[tool]
    async fn inventor_probe_fit_split(
        &self,
        Parameters(p): Parameters<modeling::ProbeFitSplit>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::probe_fit_split(a, p)).await
    }
    /// Split or trim at existing fit points or new curve stations. For loops set closed=true with at least two cuts. Keep the original as construction geometry. Retained fitted segments reuse native points. Checks deviation and optional turn limits before commit.
    #[tool]
    async fn inventor_split_fit_spline(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::FitSplit>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::FitSplit)))
            .await
    }
    /// Inspect a planar or spatial control point spline by 1-based control spline index. Read its current basis, editable vertices, protected points, and fingerprint before insertion.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_inspect_control_spline(
        &self,
        Parameters(p): Parameters<modeling::ReadControlSpline>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::inspect_control_spline(a, p))
            .await
    }
    /// Copy a fixed quadratic or cubic sketch spline with exact native weights. Inspect first with inspect_nurbs. Default requires full rebuild and reopen. Explicit snapshot_only is for standalone sketch exchange without downstream features. Sketch solve or force rebuild may strip fixed weights in Inventor 2023. Use the returned fingerprint as confirm_copy to export a separate IPT.
    #[tool]
    async fn inventor_fixed_weights_copy(
        &self,
        Parameters(p): Parameters<modeling::FixedWeightsCopy>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::fixed_weights_copy(a, p)).await
    }
    /// Review exact native weights for an open planar or spatial cubic control-point spline in a saved standalone IPT. Use inspect_control_spline first. Supply confirm_copy with the returned preview fingerprint to export an independent IPT after native rebuild and reopen checks. Never saves or edits the original.
    #[tool]
    async fn inventor_control_weights_copy(
        &self,
        Parameters(p): Parameters<modeling::ControlWeightsCopy>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::control_weights_copy(a, p))
            .await
    }
    /// Offline shape-preserving knot insertion preview. Use the source from inspect_control_spline and 1-32 normalized parameter fractions strictly inside (0,1). These are not length fractions. Returns predicted B-spline poles and insertion locations.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_control_knot_plan(
        &self,
        Parameters(p): Parameters<modeling::ControlKnotPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::control_knot_plan(p)?)))
            .await
    }
    /// Trial insert_control_knots on an idle part. Always abort and check the original curve, protected points, constraints and document state.
    #[tool]
    async fn inventor_probe_control_knots(
        &self,
        Parameters(p): Parameters<modeling::ControlKnotTrial>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::probe_control_knots(a, p)).await
    }
    /// Insert knots on a native planar or 3D control spline. Use normalized parameter fractions from control_knot_plan and a fresh inspect_control_spline fingerprint. Checks the solved curve and attachments after each insertion.
    #[tool]
    async fn inventor_insert_control_knots(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::ControlKnots>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::ControlKnots)))
            .await
    }
    /// Inspect an existing fixed NURBS. Use the returned source and fingerprint for edit_nurbs. Index is 1-based within SketchFixedSplines or SketchFixedSplines3D.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_inspect_nurbs(
        &self,
        Parameters(p): Parameters<modeling::ReadNurbs>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::inspect_nurbs(a, p)).await
    }
    /// Edit a fixed planar or spatial NURBS in place. Preview change with refine_nurbs. Existing curves require a fresh inspect_nurbs fingerprint. Preserves endpoints unless move_endpoints is explicitly enabled.
    #[tool]
    async fn inventor_edit_nurbs(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::NurbsEdit>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::FixedEdit)))
            .await
    }
    /// Move a 3D spline fit or control point, set a fit point tangent and weight or toggle curvature display.
    #[tool]
    async fn inventor_edit_spatial_spline(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::SplineEdit>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::SplineEdit)))
            .await
    }
    /// Create a sketch from trusted local DXF (text, simple XY geometry, explicit mm per unit) or project an associative DWG reference.
    #[tool]
    async fn inventor_import_sketch(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::ImportSketch>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::ImportSketch)))
            .await
    }
    /// Sweep an existing tool solid along a 3D sketch path to cut specified target bodies.
    #[tool]
    async fn inventor_solid_sweep(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::SolidSweep>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::SolidSweep)))
            .await
    }
    /// Create multi-radius, variable, face-to-face and full rounds or two-distance and angled chamfers. Station fractions are between 0 and 1.
    #[tool]
    async fn inventor_blend(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Blend>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Blend)))
            .await
    }
    /// Pattern or mirror whole bodies or features, including native along_curve layouts with optional tangent following, variable stations, and sketch-driven placements. Suppression indices include the seed at 1.
    #[tool]
    async fn inventor_pattern(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::AdvancedPattern>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(
            p,
            modeling::Step::AdvancedPattern,
        )))
        .await
    }
    /// Import a trusted saved IPT or IAM as a native derived component with optional scale, mirror, model state and body selection.
    #[tool]
    async fn inventor_derive(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Derive>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Derive)))
            .await
    }
    /// Cut a custom helical trapezoidal groove and optional relief on a single coaxial blank or bore. Optional local thread frame. Explicit profile dimensions. No standards certification.
    #[tool]
    async fn inventor_thread_cut(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::ThreadCut>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::ThreadCut)))
            .await
    }
    /// Create a multi-loop surface with inventor_patch_plan, cap a closed hole using inventor_cap_plan, bridge a gap using inventor_bridge_plan, stitch boundary edges or ordered chains, remove a stitch, delete/heal faces, ruled extension, sculpt, patch, offset, thicken, planar midsurface or unwrap. Inspect work surfaces before editing.
    #[tool]
    async fn inventor_surface(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::SurfaceEdit>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::SurfaceEdit)))
            .await
    }
    /// Move or rotate faces, match a parallel plane, offset solid faces, change a cylinder or constant fillet radius or make an independent scaled copy.
    #[tool]
    async fn inventor_direct_edit(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Direct>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Direct)))
            .await
    }
    /// Import a trusted local STEP/STP file into the active part or a new part in a recipe. Defaults to linked multibody geometry.
    #[tool]
    async fn inventor_import_step(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::StepImport>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::StepImport)))
            .await
    }
    /// Place an iFeature from a trusted IDE file, with numbered dimensions, entities, sketch geometry, vectors and oriented plane bindings. Optional file hash and table member checks.
    #[tool]
    async fn inventor_insert_ifeature(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::InsertFeature>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::InsertFeature)))
            .await
    }
    /// Batch-apply material and local or library appearances to a part, bodies or features.
    #[tool]
    async fn inventor_apply_styles(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::StyleBatch>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::StyleBatch)))
            .await
    }
    /// Check an indexed planar shell offline, including closed oriented edges, face openings and self-intersection. Get volume, area, centroid, genus and bounding box.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_planar_solid_plan(
        &self,
        Parameters(p): Parameters<modeling::PlanarSolid>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::planar_solid_plan(p)?)))
            .await
    }
    /// Add one solid as a nonparametric base feature. Retains concave planar faces and holes as oriented loops without triangulating them. Check inventor_planar_solid_plan first.
    #[tool]
    async fn inventor_planar_solid(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::PlanarSolid>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::PlanarSolid)))
            .await
    }
    /// Create a faceted base solid from a closed Rust subdivision cage. Not an Inventor Freeform feature. Maximum 1024 triangles.
    #[tool]
    async fn inventor_cage_solid(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Freeform>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Freeform)))
            .await
    }
    /// Revise a bend_part (same dimension pair), mark groups, decal image, core_cavity inputs, hole, coil, revolution axis, shell, thicken, sweep or loft. copy_as duplicates sweeps and lofts with replacement inputs.
    #[tool]
    async fn inventor_revise_feature(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Revision>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Revision)))
            .await
    }
    /// Native sheet metal face, contour flange, flange, bend, hem, fold, cut, unfold/refold, IDE punch, corner seam or ripped corner, grouped corner_round, corner_chamfer, face or point based rip and lofted_flange (die formed or press brake). Use current 1-based indices, mm and degrees. In a new recipe this selects the metric sheet metal template.
    #[tool]
    async fn inventor_sheet_feature(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::MetalFeature>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::MetalFeature)))
            .await
    }
    /// Rename, suppress or unsuppress a named feature.
    #[tool]
    async fn inventor_edit_feature(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Edit>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Edit)))
            .await
    }
    /// Add a numeric user parameter with an Inventor unit and expression.
    #[tool]
    async fn inventor_add_parameter(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Parameter>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Parameter)))
            .await
    }
    /// Apply a material by exact asset name from the part or a named installed library.
    #[tool]
    async fn inventor_set_material(
        &self,
        Parameters(p): Parameters<modeling::EditRequest<modeling::Material>>,
    ) -> CallToolResult {
        self.model(Ok(modeling::Job::single(p, modeling::Step::Material)))
            .await
    }

    /// Inspect bodies, faces and edges in a local IPT with Apprentice 2023. Reads disk geometry without live Inventor.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_file_geometry(
        &self,
        Parameters(p): Parameters<modeling::FileGeometry>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::file_geometry(p)?)))
            .await
    }
    /// Plan a flat, byte-preserving local Inventor package. Resolve missing native references with explicit same-ancestry bindings. Inspect the files, repairs and fingerprint before copying.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_pack_plan(
        &self,
        Parameters(p): Parameters<dependencies::pack::PackPreview>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(dependencies::pack::pack_plan(p)?)))
            .await
    }
    /// Collect a reviewed pack_plan in a new output folder. Reopen with Apprentice and verify every native reference stays in the folder. No original file is overwritten.
    #[tool]
    async fn inventor_pack_copy(
        &self,
        Parameters(p): Parameters<dependencies::pack::PackCopy>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(dependencies::pack::pack_copy(p)?)))
            .await
    }
    /// Trace file dependencies and consumers across saved IPT/IAM/IDW/DWG/IPN roots or the active document. Review missing links, identity candidates and existing or proposed cycles. File IDs are 1-based. Inspect only trusted models.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_file_dependencies(
        &self,
        Parameters(p): Parameters<dependencies::DependencyRequest>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(dependencies::inspect(p)?))).await
    }
    /// Inspect a trusted IPT, IAM, IDW or Inventor DWG on disk with Autodesk Apprentice 2023. No live editor required.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_read_file(&self, Parameters(p): Parameters<Open>) -> CallToolResult {
        self.sta(move || Ok(json(cad::read_file(p)?))).await
    }
    /// Inspect planar polygon nesting, regions, area, perimeter, centroid and optional extruded or revolved volume offline. Omit repeated closing points.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_region_plan(
        &self,
        Parameters(p): Parameters<profile::regions::RegionPlan>,
    ) -> CallToolResult {
        match profile::regions::region_plan(p) {
            Ok(r) => json(r),
            Err(e) => error(e),
        }
    }
    /// Extrude or revolve closed polygons on XY. Optional additional_loops_mm supports cutouts, islands and disjoint regions. Create a new part, join or cut. Revolve around X.
    #[tool]
    async fn inventor_profile(
        &self,
        Parameters(p): Parameters<profile::Profile>,
    ) -> CallToolResult {
        self.cad(move |a| profile::create(a, p)).await
    }
    /// Round or chamfer specified first-body edge indices. Refresh after each operation.
    #[tool]
    async fn inventor_edge_finish(
        &self,
        Parameters(p): Parameters<profile::EdgeFinish>,
    ) -> CallToolResult {
        self.cad(move |a| profile::finish(a, p)).await
    }
    /// Set 1 to 50 numeric Inventor parameter expressions with units and parameter references in one transaction.
    #[tool]
    async fn inventor_set_expressions(
        &self,
        Parameters(p): Parameters<Formulas>,
    ) -> CallToolResult {
        self.cad(move |a| cad::formulas(a, p)).await
    }
    /// Test connectivity without launching Inventor.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_status(&self) -> CallToolResult {
        self.sta(|| Ok(json(cad::status()?))).await
    }
    /// Validate a plate offline. Returns nominal volume and hole centers in mm. No model is created.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_plan_plate(&self, Parameters(p): Parameters<Plate>) -> CallToolResult {
        match p.plan() {
            Ok(v) => json(v),
            Err(e) => error(e),
        }
    }
    /// Render a saved or active IPT body or offline cage as an inline PNG. Optional zebra reflection bands or draft (green positive, yellow under threshold, red negative). Eye is the direction toward the viewer.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_render_body(
        &self,
        Parameters(p): Parameters<modeling::RenderBody>,
    ) -> CallToolResult {
        self.sta(move || {
            Ok(CallToolResult::success(vec![ContentBlock::image(
                STANDARD.encode(modeling::render(p)?),
                "image/png",
            )]))
        })
        .await
    }
    /// Render a saved IAM or active assembly to an inline PNG with color legend. Optional root-to-leaf paths, radial expansion factor and view direction.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_render_assembly(
        &self,
        Parameters(p): Parameters<modeling::AssemblyView>,
    ) -> CallToolResult {
        self.sta(move || {
            let (legend, png) = modeling::render_assembly(p)?;
            Ok(CallToolResult::success(vec![
                ContentBlock::text(legend.to_string()),
                ContentBlock::image(STANDARD.encode(png), "image/png"),
            ]))
        })
        .await
    }
    /// Save a fresh PNG baseline and SHA-256 from a body, assembly, active viewport or local PNG. Viewport capture does not refit.
    #[tool]
    async fn inventor_visual_baseline(
        &self,
        Parameters(p): Parameters<modeling::VisualBaseline>,
    ) -> CallToolResult {
        self.sta(move || modeling::baseline(p).map(visual_result))
            .await
    }
    /// Compare a trusted reference PNG to the active orthographic IPT viewport. Check subpixel alignment accuracy against held-out point pairs, map changed pixel samples to visible native faces and creating features, and report misses and uncertainty. No edits.
    #[tool]
    async fn inventor_visual_trace(
        &self,
        Parameters(p): Parameters<modeling::VisualTrace>,
    ) -> CallToolResult {
        self.sta(move || modeling::visual_trace(p).map(visual_result))
            .await
    }
    /// Compare equal-sized PNG, body, assembly, plastic or viewport images. Optional integer translation or similarity alignment (automatic or landmarks) for subpixel translation, uniform zoom and rotation. Watch labeled rectangles and apply local limits. Return changed regions, pass/fail, original PNGs and a difference map. Pixel checks do not certify geometry.
    #[tool]
    async fn inventor_visual_compare(
        &self,
        Parameters(p): Parameters<modeling::VisualCompare>,
    ) -> CallToolResult {
        self.sta(move || modeling::visual_compare(p).map(visual_result))
            .await
    }
    /// Return the active viewport as an inline PNG image.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_capture(&self, Parameters(p): Parameters<Target>) -> CallToolResult {
        self.sta(move || {
            let image = output::capture(&cad::connect()?, p)?;
            Ok(CallToolResult::success(vec![ContentBlock::image(
                STANDARD.encode(image),
                "image/png",
            )]))
        })
        .await
    }
    /// List visible Inventor documents and active ID.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_documents(&self) -> CallToolResult {
        self.cad(cad::list).await
    }
    /// Inspect the active document, iProperties, state, bounds and counts.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_inspect(&self) -> CallToolResult {
        self.cad(cad::inspect).await
    }
    /// Open a trusted local IPT/IAM/IDW/DWG by absolute path. Only open files the user requested.
    #[tool]
    async fn inventor_open(&self, Parameters(p): Parameters<Open>) -> CallToolResult {
        self.cad(move |a| cad::open(a, p)).await
    }
    /// Activate an already visible document by ID.
    #[tool]
    async fn inventor_activate(&self, Parameters(p): Parameters<Target>) -> CallToolResult {
        self.cad(move |a| {
            let d = cad::find(a, &p.document_id)?;
            d.call("Activate", vec![])?;
            cad::summary(&d)
        })
        .await
    }
    /// Edit a Design Tracking iProperty if its value matches expected.
    #[tool]
    async fn inventor_set_property(
        &self,
        Parameters(p): Parameters<PropertyEdit>,
    ) -> CallToolResult {
        self.cad(move |a| cad::property(a, p)).await
    }
    /// List part or assembly parameters, names, units and expressions.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_parameters(&self, Parameters(p): Parameters<Page>) -> CallToolResult {
        self.cad(move |a| cad::parameters(a, p)).await
    }
    /// Replace one editable length expression with a positive mm value. Prefer MCP_ user parameters.
    #[tool]
    async fn inventor_set_length(&self, Parameters(p): Parameters<Change>) -> CallToolResult {
        self.cad(move |a| cad::change(a, p)).await
    }
    /// Create a native parametric rectangular part, optional four holes and vertical corner fillets.
    #[tool]
    async fn inventor_plate(&self, Parameters(p): Parameters<Plate>) -> CallToolResult {
        self.cad(move |a| part::plate(a, p, false)).await
    }
    /// Create an editable cylinder or concentric tube.
    #[tool]
    async fn inventor_cylinder(&self, Parameters(p): Parameters<Cylinder>) -> CallToolResult {
        self.cad(move |a| part::cylinder(a, p)).await
    }
    /// Join or cut a circular extrusion from origin XY on the active part.
    #[tool]
    async fn inventor_circular_feature(
        &self,
        Parameters(p): Parameters<Feature>,
    ) -> CallToolResult {
        self.cad(move |a| part::feature(a, p)).await
    }
    /// List straight edges of the first body. Refresh indices after each edit.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_linear_edges(&self, Parameters(p): Parameters<Page>) -> CallToolResult {
        self.cad(move |a| part::edges(a, p)).await
    }
    /// Read sheet metal rules, current thickness, bend radius and unfold settings.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_sheet_rules(&self, Parameters(p): Parameters<Target>) -> CallToolResult {
        self.cad(move |a| part::sheet_rules(a, p)).await
    }
    /// Activate a listed sheet rule with an optional thickness override. Omitting thickness uses rule thickness.
    #[tool]
    async fn inventor_sheet_style(
        &self,
        Parameters(p): Parameters<part::MetalStyle>,
    ) -> CallToolResult {
        self.cad(move |a| part::sheet_style(a, p)).await
    }
    /// Override a bend order using the current flat_bends index, id and order. Re-read all bend results after the change.
    #[tool]
    async fn inventor_bend_order(
        &self,
        Parameters(p): Parameters<part::BendOrder>,
    ) -> CallToolResult {
        self.cad(move |a| part::set_bend_order(a, p)).await
    }
    /// Inspect sheet metal model bends (not flat pattern result indices) for selective unfold/refold.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_model_bends(&self, Parameters(p): Parameters<Page>) -> CallToolResult {
        self.cad(move |a| part::model_bends(a, p)).await
    }
    /// List flat pattern bend results including side, direction, angle, radius and endpoints.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_flat_bends(&self, Parameters(p): Parameters<Page>) -> CallToolResult {
        self.cad(move |a| part::bends(a, p)).await
    }
    /// Export parts-only or all-level structured BOM to XLSX. Enables and expands the corresponding view if required, modifying the assembly.
    #[tool]
    async fn inventor_bom_workbook(
        &self,
        Parameters(p): Parameters<assembly::BomWorkbook>,
    ) -> CallToolResult {
        self.cad(move |a| assembly::bom_workbook(a, p)).await
    }
    /// Create a sheet metal face from the metric sheet metal template, with optional holes and corner radius.
    #[tool]
    async fn inventor_sheet_metal(&self, Parameters(p): Parameters<Plate>) -> CallToolResult {
        self.cad(move |a| part::plate(a, p, true)).await
    }
    /// Add a sheet-metal flange on one linear edge of the first body.
    #[tool]
    async fn inventor_flange(&self, Parameters(p): Parameters<part::Flange>) -> CallToolResult {
        self.cad(move |a| part::flange(a, p)).await
    }
    /// Create or inspect a native sheet metal flat pattern before DXF export.
    #[tool]
    async fn inventor_unfold(&self, Parameters(p): Parameters<Target>) -> CallToolResult {
        self.cad(move |a| part::unfold(a, p)).await
    }
    /// Create a new metric assembly from the default template.
    #[tool]
    async fn inventor_new_assembly(&self) -> CallToolResult {
        self.cad(move |a| cad::summary(&cad::new_doc(a, cad::ASSEMBLY)?))
            .await
    }
    /// Preview assembly tools offline. For revolve use loops_mm in local XY with nonnegative radial Y and signed angle_deg around X. For sweep use loops_mm and tangent line/arc segments, starting along direction (+Z), turning toward local +Y for positive angles. For spatial_sweep use polygon, circle or closed contour sections and tangent segments. bend_plane_deg rotates the bend direction from transported +Y toward +X. Bezier control_mm uses three [forward,lateral] poles from each start, first along the positive tangent. Optional guide.offset_mm must start on the outer perimeter. Bezier offsets without an independent rail must be binormal. Use end_scale only for one line, or guide.rail with tangent cubic spans in absolute local XYZ. For space curves use bezier_3d with absolute local XYZ and/or spatial=true on guide spans. Use split_features=true for one IAM sweep per unguided planar leg in one transaction. For a chain of bezier_3d spans, explicitly add biarc_tolerance_mm to fit tangent arcs. Only the centerline is bounded. Estimates use the fitted path. source_3d optionally checks the original occurrence geometry without editing the part. Direct 3D proxy sweeps are preview-only. Each normal plane of the primary path must cross the guide once in forward order. Use scaling xy or none. Omit depth_mm, to_plane, to_face for all path cuts. Check assembly cutting coordinates and straight or tapered tap and clearance sizes without opening an assembly. Straight taps default to tap_drill offline. For tap.tapered=true use an internal sheet and designation only, plus optional left_handed. Diameter is the reference pilot drill. Layouts include rectangular, circular, mirror, sketch (points_mm) along_polyline (points_mm plus cumulative stations_mm) and along_curve (line, arc, cubic or rational_cubic with equal, pitch or stations). First sketch point anchors the seed. Suppression uses 1-based element numbers. Use assembly_cut_plan to check continuous stock for partial taps, including through-all.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_cut_layout(
        &self,
        Parameters(p): Parameters<modeling::AssemblyCutLayout>,
    ) -> CallToolResult {
        match modeling::assembly_cut_layout(p) {
            Ok(r) => json(r),
            Err(e) => error(e),
        }
    }
    /// List assembly work planes or those of a part or subassembly by path. Saved IAMs expose computed origin planes only. Active IAMs expose native names and geometry. Use eligible to_plane objects with assembly_cut_plan.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_cut_planes(
        &self,
        Parameters(p): Parameters<modeling::AssemblyCutPlanes>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::assembly_cut_planes(p)?)))
            .await
    }
    /// List occurrence faces in a saved or live IAM, with world planes or trimmed curved faces for a to_face cut (solution required on curved faces), complete cylindrical thread_band or thread_cone selections for assembly_thread_plan (local edges in ends_mm order), cylindrical bands for thread_engagement, and assembly geometry_version. Indices start at one.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_cut_faces(
        &self,
        Parameters(p): Parameters<modeling::AssemblyCutFaces>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::assembly_cut_faces(p)?)))
            .await
    }
    /// List 1-based edges, adjacent faces, endpoints and geometry_version of an occurrence solid. Use a saved or active IAM.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_cut_edges(
        &self,
        Parameters(p): Parameters<modeling::AssemblyCutEdges>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::assembly_cut_edges(p)?)))
            .await
    }
    /// List root IAM browser objects by kind for a client group. Select feature, sketch, plane, axis or point. Availability depends on Inventor.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_feature_tree(
        &self,
        Parameters(p): Parameters<modeling::AssemblyFeatureTree>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::assembly_feature_tree(p)?)))
            .await
    }
    /// List selectable open curves on a named IAM sketch, or a component's 3D sketch using occurrence. Use returned source objects in assembly_cut_edit_plan. Requires an active IAM.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_cut_curves(
        &self,
        Parameters(p): Parameters<modeling::CutCurves>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::assembly_cut_curves(a, p)).await
    }
    /// Offline sketch point mapping for along_curve or sketch_points. Input positions are assembly XYZ mm. Use point_sources per new station, 0 adds and unlisted old points are deleted. First source must be 1. Input suppress uses station order. Output uses final sketch order. Use assembly_pattern_edit_plan to check the native plane, point keys and participants.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_locator_plan(
        &self,
        Parameters(p): Parameters<modeling::LocatorPlan>,
    ) -> CallToolResult {
        match modeling::assembly_locator_plan(p) {
            Ok(r) => json(r),
            Err(e) => error(e),
        }
    }
    /// Sample a planar route or a 3D cylindrical helix offline (rational_cubic uses four positive weights in traversal order) or read a native IAM sketch chain of lines, circular arcs, elliptical_arc and open, clamped, positive-weight splines of degree 1-3 (spline, fixed_spline, control_point_spline). Use kind=part_sketch with document_id, occurrence and guide to sample those same curve types on a grounded top-level IPT in active IAM coordinates. For nested_part_sketch supply path (2-32 exact occurrence names, root first) instead of occurrence. Each parent must be a rigid grounded IAM, the leaf a grounded standalone IPT. Use segment_curve_indices to map resolved spans to one-based input curves when a spline or elliptical arc is present. Output right-handed station frames in assembly XYZ, mm and degrees. The matrix columns are tangent, side, normal, position. Helix normals point radially outward. Axial height and sweep are signed. These are placement frames. Sketch-driven hole copies use translation only.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_path_frames(
        &self,
        Parameters(p): Parameters<modeling::PathFrames>,
    ) -> CallToolResult {
        if p.needs_inventor() {
            self.motion_group(move |a| modeling::assembly_path_frames(Some(a), p))
                .await
        } else {
            self.sta(move || Ok(json(modeling::assembly_path_frames(None, p)?)))
                .await
        }
    }
    /// Check circular openings on shared IAM participants. Use source.kind=active with document_id, or snapshot with a previous holes list. Contact at or below minimum_web_mm fails. Pairs use one-based indices into holes. Includes enabled direct and supported nested pattern copies, counterbores, countersinks and spotfaces. Default active and snapshot compare coplanar openings only. Use active_bores with document_id or bore_snapshot with bores to compare finite drill volumes on different planes, including sidewalls, tips and recesses. opening.normal points into the cut. Through extents are conservative. Envelopes are not clipped by stock edges, voids, or IPT features.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_hole_clearance(
        &self,
        Parameters(p): Parameters<modeling::HoleClearance>,
    ) -> CallToolResult {
        let timeout = worker::motion_timeout(
            std::env::var_os("INVENTOR_MCP_TIMEOUT_SECONDS").is_some(),
            self.timeout,
        );
        self.sta_with_timeout(timeout, move || {
            Ok(json(modeling::assembly_hole_clearance(p)?))
        })
        .await
    }
    /// For a nested pattern, set target.inner_kind to the inner pattern kind and target.seed to its pattern name. Use suppress for outer, inner_suppress for inner elements or rebind to another existing inner pattern. For a direct pattern, inspect an existing IAM rectangular, circular or sketch pattern with one plain hole or a single-state through counterbore, countersink or positive-depth spotface. For recessed holes, seed_diameter_mm edits the pilot. Recess diameter and depth or included angle stay fixed. Review hole_clearance against other coplanar IAM openings on shared participants. Optional change.minimum_web_mm also checks within_pattern including suppressed stations. Require more than the requested web plus 0.00001 mm. Keep all stations coplanar, aligned and clear of one another, even when suppressed. Rebind to the same hole type. Supply change for a fingerprint. Indices start at 1 (seed). Replace suppress when counts change. For along_curve, sketch_guide and sketch_points use point_sources to resize, 0 adds a station and unlisted old points are deleted. Supply suppress in station order. Use sketch_guide to link an independent line, arc, elliptical_arc or supported clamped spline chain starting at the seed, refresh_guide to resample it explicitly or detach_guide to retain only the locator points. Use rebind with an earlier seed name and replace_feature_key=identities.feature to rebuild the pattern. Old pattern and layout parameter references become invalid. Distances in mm, incremental angles in degrees.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_pattern_edit_plan(
        &self,
        Parameters(p): Parameters<modeling::PatternReview>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_pattern_edit_plan(a, p))
            .await
    }
    /// Trial a fingerprinted IAM pattern change. Verify the requested minimum web, native identities, transforms and participant volumes, then abort and verify restoration. Does not save.
    #[tool]
    async fn inventor_assembly_pattern_edit_trial(
        &self,
        Parameters(p): Parameters<modeling::PatternEdit>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_pattern_edit_trial(a, p))
            .await
    }
    /// Apply a reviewed IAM pattern change after assembly_pattern_edit_trial. Rebind deletes and recreates the pattern. Point edits delete unlisted locators. Recheck minimum web on regenerated geometry. Transactional. Does not save.
    #[tool]
    async fn inventor_assembly_pattern_edit(
        &self,
        Parameters(p): Parameters<modeling::PatternEdit>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_pattern_edit(a, p))
            .await
    }
    /// Inspect an existing IAM revolve, sweep or hole by exact name. Omit change to inspect. For offline comparison use source.kind=snapshot with the returned state and, for sweep replacement, curves from assembly_cut_curves. Only active reviews with a change produce a fingerprint. Angles are relative to native axis direction. Hole centers are local sketch XY in mm. Use dimensioned_hole for independent horizontal and vertical distances to a common grounded point. For shared fixed datums use linked_hole.driver with index and position_mm. driver_indices identifies the primary X and Y center indices. Review all propagated moves. Use sweep_spline for fixed and control-point splines on an IAM path or guide. Inspect leg.nurbs first, then specify segment and ordered edits (set_pole uses assembly XYZ in mm). Keep endpoints and by default tangents. Fixed splines also support interior knot edits. Nonuniform weights are preview-only unless you specify polynomial_tolerance_mm on that segment and review the conversion bound. Use sweep_route with path or guide entries selecting segment (one-based), length_mm for lines, radius_mm or angle_deg for existing arcs. Preserves feature and curve identities, carries the rest of the chain and keeps each original sketch plane. For a single fully constrained axis-aligned path with a grounded start, length_mm can update an independent distance or its one exclusive local IAM user length. In route_guard.path.mode=user_length only the named user literal changes. For a fully constrained orthogonal polyline on one IAM sketch with grounded start and no guide, use literal lengths or direct references to local user lengths. Review route_guard.path.mode=driving_chain, segments[].parameter and optional segments[].user. All direct references to one user length need identical targets. In a driving_chain or driving_bend, line lengths and arc radii may mix literals, direct user references and affine formulas. A single positive local length can also drive a monotone quadratic square root such as sqrt(Rail * Rail + 3 mm * 3 mm) or positive quadratic length such as Rail * Rail / 8 mm + 3 mm. A uniquely solved nonlinear input can also drive coupled affine lengths. Two positive drivers may be constrained by sqrt(Rail * Rail + TrimRail * TrimRail) and a compatible signed affine expression. Each formula may use several independent local lengths, sums, differences, explicit length offsets and positive ul scales. Review segments[].users for coupled inputs. Select all dependent lengths and radii in a connected group together. Targets must uniquely determine every positive input and reproduce all original expressions. Use radius_mm, not arc length. Review segments[].formula and the solved route_guard. Extra dependents block edits. For fully constrained tangent quarter turns between orthogonal lines (driving_bend), edit length_mm on lines and radius_mm on arcs. Directly tangent quarter arcs may share an aligned radial joint between leading and trailing lines. Review the center ordering, tangencies and shared constraint before resizing. These right angles are fixed. For tangent_turn bends with independent two-line dimensions and aligned exits, set angle_deg between 0 and 180 on the arc, optionally with radius_mm in the same entry. Review angle.parameter, angle.supplementary, center_key and both tangent_keys. The solved result includes route_guard for angle-driven paths. Offline arcs need arc_mid_mm. Use sweep_vertices with after (1-based leg) and position_mm (assembly XYZ) for moving existing line ends. Use sweep_trace to copy a planar line chain's geometry while retaining original IDs. To rebind an unguided path explicitly use sweep_rebuild with replace_feature_key=identities.feature. This replaces the native feature and its parameters, invalidating their references. The legacy sweep.path remains preview-only.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_cut_edit_plan(
        &self,
        Parameters(p): Parameters<modeling::CutEditPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::assembly_cut_edit_plan(p)?)))
            .await
    }
    /// Read work points, axes or planes of an assembly or an occurrence, including nested parts, in local and root assembly coordinates. Provide the exact occurrence name at each level or [] for the root. Distances are in mm. Use next_offset for more results.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_datums(
        &self,
        Parameters(p): Parameters<modeling::AssemblyDatums>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_datums(a, p))
            .await
    }
    /// Compare literal or formula-driven user lengths from one top-level IPT participant to the target IAM user lengths that drive shared hole centers. Supply the full set of dependent hole features and ordered source-to-target bindings. Reports pending writes in mm and a fingerprint if needed. Does not change the part.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_hole_group_sync_plan(
        &self,
        Parameters(p): Parameters<modeling::HoleGroupSyncPlan>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_hole_group_sync_plan(a, p))
            .await
    }
    /// Try a reviewed one-way transfer of IPT lengths into assembly hole group parameters. Check the source identities, formulas, actual hole centers and restoration.
    #[tool]
    async fn inventor_assembly_hole_group_sync_trial(
        &self,
        Parameters(p): Parameters<modeling::HoleGroupSync>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_hole_group_sync_trial(a, p))
            .await
    }
    /// Synchronize assembly hole group lengths after a successful trial. Uses a transaction and explicit refresh. Does not save, alter the source IPT or install a background link.
    #[tool]
    async fn inventor_assembly_hole_group_sync(
        &self,
        Parameters(p): Parameters<modeling::HoleGroupSync>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_hole_group_sync(a, p))
            .await
    }
    /// Inspect 2-16 IAM hole features sharing length parameters. Select all dependent groups. Optional writes are ordered, in mm, by literal XY or user length name. Snapshot preview is offline. Active plans include a fingerprint.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_hole_groups_plan(
        &self,
        Parameters(p): Parameters<modeling::HoleGroupsPlan>,
    ) -> CallToolResult {
        let timeout = worker::motion_timeout(
            std::env::var_os("INVENTOR_MCP_TIMEOUT_SECONDS").is_some(),
            self.timeout,
        );
        self.sta_with_timeout(timeout, move || {
            Ok(json(modeling::assembly_hole_groups_plan(p)?))
        })
        .await
    }
    /// Recompute every selected IAM hole group after each reviewed write. Check centers, identities, participants and volumes. Roll back and verify history. Does not save.
    #[tool]
    async fn inventor_assembly_hole_groups_trial(
        &self,
        Parameters(p): Parameters<modeling::HoleGroupsEdit>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_hole_groups_trial(a, p))
            .await
    }
    /// Apply reviewed IAM hole-group dimension changes in one transaction. Use the exact feature order, writes and fingerprint from the active plan after a successful trial. Does not save.
    #[tool]
    async fn inventor_assembly_hole_groups(
        &self,
        Parameters(p): Parameters<modeling::HoleGroupsEdit>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_hole_groups(a, p))
            .await
    }
    /// Temporarily edit an existing IAM cut using the active plan and fingerprint. Check identities, regenerated geometry and participant volumes, abort and verify restoration. Does not save. Clean saved IAMs use an automatically removed temporary copy in the same folder. Modified IAMs use an aborted transaction on the active document. Checks undo/redo IDs.
    #[tool]
    async fn inventor_assembly_cut_edit_trial(
        &self,
        Parameters(p): Parameters<modeling::CutEdit>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_cut_edit_trial(a, p))
            .await
    }
    /// Apply a reviewed IAM edit. Only sweep_rebuild deletes and replaces a feature. It invalidates old feature and parameter references. Use the exact active plan after assembly_cut_edit_trial. Transactional, does not save.
    #[tool]
    async fn inventor_assembly_cut_edit(
        &self,
        Parameters(p): Parameters<modeling::CutEdit>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_cut_edit(a, p))
            .await
    }
    /// Experimental IAM chamfer, fillet, move_face or client preflight. Use target and geometry_version from assembly_cut_edges, or names from assembly_feature_tree. Saved IAM plans are read-only.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_feature_plan(
        &self,
        Parameters(p): Parameters<modeling::AssemblyFeaturePlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::assembly_feature_plan(p)?)))
            .await
    }
    /// Experimentally create the reviewed assembly feature, abort and verify rollback. Requires active assembly_feature_plan fingerprint. Clean saved IAMs use an automatically removed temporary copy in the same folder. Modified IAMs use an aborted transaction on the active document. Checks undo/redo IDs.
    #[tool]
    async fn inventor_assembly_feature_trial(
        &self,
        Parameters(p): Parameters<modeling::AssemblyFeature>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::assembly_feature_trial(a, p))
            .await
    }
    /// Apply one experimental native IAM feature in a transaction. Run assembly_feature_trial first and use the exact active plan and fingerprint. Does not save.
    #[tool]
    async fn inventor_assembly_feature(
        &self,
        Parameters(p): Parameters<modeling::AssemblyFeature>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::assembly_feature(a, p)).await
    }
    /// Review a standalone cosmetic thread on a complete cylindrical or conical occurrence wall. Get geometry_version and 1-based local end edges from assembly_cut_faces. Includes modeled diameter, thread.xls pitch, handedness, offset, depth and world endpoints. Saved IAMs are read-only. Recheck the fingerprint before trial or commit.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_thread_plan(
        &self,
        Parameters(p): Parameters<modeling::AssemblyThreadPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::assembly_thread_plan(p)?)))
            .await
    }
    /// Temporarily create the reviewed standalone assembly thread and abort. Verifies the native spec, placement, participant, unchanged volumes and rollback. Clean saved IAMs use an automatically removed temporary copy in the same folder. Modified IAMs use an aborted transaction on the active document. Checks undo/redo IDs.
    #[tool]
    async fn inventor_assembly_thread_trial(
        &self,
        Parameters(p): Parameters<modeling::AssemblyThread>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::assembly_thread_trial(a, p))
            .await
    }
    /// Add a native assembly-level cosmetic thread to one existing shaft or bore using the exact thread and fingerprint from a fresh active assembly_thread_plan. No drilling or material removal.
    #[tool]
    async fn inventor_assembly_thread(
        &self,
        Parameters(p): Parameters<modeling::AssemblyThread>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::assembly_thread(a, p)).await
    }
    /// Inspect native cosmetic thread runs and unthreaded regions on cylindrical and conical walls of an assembly part. Reports actual origins, ends, hand, pitch and model-to-catalog taper comparisons. Use an active IAM for native ThreadInfos, and exact names from assembly_tree. Pages of 50 faces.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_thread_runs(
        &self,
        Parameters(p): Parameters<modeling::ThreadRuns>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::thread_runs(p)?))).await
    }
    /// Measure unique axial engagement of segmented straight or tapered shaft and bore walls in an assembly. Use face indices and geometry_version from thread_runs. Defaults to native thread intervals. Geometry basis explicitly assumes threaded walls after exclusions. Reports gaps, world endpoints, total and longest continuous engagement. No fit or strength certification.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_thread_engagement_segments(
        &self,
        Parameters(p): Parameters<modeling::SegmentEngagement>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::thread_engagement_segments(p)?)))
            .await
    }
    /// Predict native tapered tapped hole cross-sections, countersink intersection, pilot, drill point, marking, floor and volume in uniform stock, using the target TappedHoleDiameter setting. No open document required.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_taper_hole_profile(
        &self,
        Parameters(p): Parameters<modeling::TaperHole>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::taper_hole_profile(p)?)))
            .await
    }
    /// Predict nominal tapered thread pitch diameters at axial stations from Inventor thread.xls. Internal starts at the large mouth, external at the small end. No document edits or CAD connection.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_taper_thread_profile(
        &self,
        Parameters(p): Parameters<modeling::TaperProfile>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::taper_thread_profile(p)?)))
            .await
    }
    /// Measure axial overlap of actual straight shaft and bore faces in an active or saved assembly. Use thread_band entries and geometry_version from assembly_cut_faces. Supply a head-to-tip direction, pitch and any unthreaded or runout allowances. No strength or thread compatibility inference.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_thread_engagement(
        &self,
        Parameters(p): Parameters<modeling::ThreadEngagement>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::thread_engagement(p)?)))
            .await
    }
    /// Use exact part names or complete nested paths from assembly_tree. For fully bound 3D paths, inspect ordered_proxy_chains for checks of the complete oriented path and guide. Pass the returned proxy_binding as expected_proxy_binding to reject changed owners, curves, ordering or cut settings. Use refresh_proxy_key with the original cut and prior proxy_refresh_key to reread modified cubic sources with matching identities, including an independent 3D guide on a fixed straight spine. This read-only review does not create a native assembly sweep. Preview assembly-level revolve, planar and spatial tangent sweep cuts (see assembly_cut_layout), drills (diameter_mm, straight or tapered tap or standard clearance, counterbore, spotface, countersink, optional tip angle and minimum axial floor) or multi-contour polygon cuts with islands in an active or saved IAM. Reports material removed per active element including sketch and along_polyline layouts and excluded occurrences. excluded_intersections combines excluded_confirmed (positive lower bound) and excluded_uncertain (upper bound only) on the tessellated stock. Supports depth, through-all, a planar or curved face from assembly_cut_faces (curved to_face requires solution=farthest or nearest, no extension, multiple-hit nearest defaults to preview. Set nearest_section=true for supported rectangular cuts ending on cylinders or cubic ruled surfaces or coaxial plain bores ending on spheres. Records the source face identity without a live link), or to_plane (fixed, origin or named) from assembly_cut_planes. Partial thread depth must fit continuous stock over the full thread diameter of one selected body per profile, starting at the cutting plane or recess bottom. Tapered taps estimate pilot removal only. Use assembly_cut_trial for the native geometry. Only live plans can be applied.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_cut_plan(
        &self,
        Parameters(p): Parameters<modeling::AssemblyCutPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(modeling::assembly_cut_plan(p)?)))
            .await
    }
    /// Compute exact spline poles, rational weights and knots in assembly coordinates for a component sweep variant. No Inventor connection or file needed. Use assembly_sweep_variant_plan to check the target IAM.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_sweep_variant_layout(
        &self,
        Parameters(p): Parameters<modeling::SweepVariantLayout>,
    ) -> CallToolResult {
        match modeling::assembly_sweep_variant_layout(p) {
            Ok(r) => json(r),
            Err(e) => error(e),
        }
    }
    /// Preview an exact nonplanar sweep in independent copies of selected parts. For a saved flat IAM and standalone IPT components, with spatial_sweep in assembly coordinates. Returns a fingerprint for the variant trial and export, never changes the active assembly.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_sweep_variant_plan(
        &self,
        Parameters(p): Parameters<modeling::SweepVariantPlan>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::assembly_sweep_variant_plan(a, p))
            .await
    }
    /// Trial each reviewed sweep in an isolated IPT, verify native path, optional rail, section and volume then roll back. Does not replace occurrences or save.
    #[tool]
    async fn inventor_assembly_sweep_variant_trial(
        &self,
        Parameters(p): Parameters<modeling::AssemblyCut>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::assembly_sweep_variant_trial(a, p))
            .await
    }
    /// Export a new independent IAM package under INVENTOR_MCP_OUTPUT. Uses a fresh assembly_sweep_variant_plan fingerprint. One native 3D sweep per selected IPT copy. Keeps original IAM and IPT files untouched. Reopens to verify geometry and references.
    #[tool]
    async fn inventor_assembly_sweep_variant(
        &self,
        Parameters(p): Parameters<modeling::AssemblyCut>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::assembly_sweep_variant(a, p))
            .await
    }
    /// Read an exported sweep variant in the active IAM. Use the original spatial_sweep cut and optionally the exported identity_sha256. Checks native IPT features, path, guide, section and selected occurrences without editing.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_sweep_variant_audit(
        &self,
        Parameters(p): Parameters<modeling::SweepVariantAudit>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::assembly_sweep_variant_audit(a, p))
            .await
    }
    /// Audit a single native spatial IAM sweep against its bound proxy sources or an existing split_features IAM sweep against its original cut. Checks oriented paths, section edges including holes, health and participants. Pass expected_identity_sha256 from an earlier audit to check native feature, profile sketch and participant identities after reopening. Does not edit.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_assembly_sweep_audit(
        &self,
        Parameters(p): Parameters<modeling::AssemblySweepAudit>,
    ) -> CallToolResult {
        self.cad(move |a| modeling::assembly_sweep_audit(a, p))
            .await
    }
    /// With prepare_spatial_profile and a fresh expected_proxy_binding, trial the native section only. No sweep or removal.
    /// Temporarily build the reviewed assembly cut and pattern, measure actual removal and thread data, then abort and verify rollback. Requires the same active document, cut and current fingerprint as assembly_cut. Does not save. If rollback verification fails inspect the assembly before editing. Clean saved IAMs use an automatically removed temporary copy in the same folder. Modified IAMs use an aborted transaction on the active document. Checks undo/redo IDs.
    #[tool]
    async fn inventor_assembly_cut_trial(
        &self,
        Parameters(p): Parameters<modeling::AssemblyCut>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_cut_trial(a, p))
            .await
    }
    /// For an interactive spatial sweep, provide prepare_spatial_profile with sketch_name, expected_proxy_binding and confirm_profile_only=true to create only the reviewed native section after an isolated trial. Finish the sweep manually, then verify with assembly_sweep_audit.
    /// Create a native hole group, extruded, revolved or swept cut and optional native pattern for reviewed assembly leaf occurrences, including nested part paths. Requires a fresh active assembly_cut_plan fingerprint.
    #[tool]
    async fn inventor_assembly_cut(
        &self,
        Parameters(p): Parameters<modeling::AssemblyCut>,
    ) -> CallToolResult {
        self.motion_group(move |a| modeling::assembly_cut(a, p))
            .await
    }
    /// Insert a trusted local saved IPT or IAM using translation and optional Z rotation.
    #[tool]
    async fn inventor_place(&self, Parameters(p): Parameters<assembly::Place>) -> CallToolResult {
        self.cad(move |a| assembly::place(a, p)).await
    }
    /// List top-level occurrences, their names, placement and state.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_occurrences(&self, Parameters(p): Parameters<Page>) -> CallToolResult {
        self.cad(move |a| assembly::occurrences(a, p)).await
    }
    /// Report native translational and rotational degrees of freedom, vectors and center in the active IAM. Parents are ordered from root to immediate parent.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_occurrence_freedom(
        &self,
        Parameters(p): Parameters<assembly::Freedom>,
    ) -> CallToolResult {
        self.cad(move |a| assembly::freedom(a, p)).await
    }
    /// Inspect part geometry in assembly coordinates. 1-based body and entity indices. 5890 planar faces, 5124 circles.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_occurrence_geometry(
        &self,
        Parameters(p): Parameters<assembly::OccGeometry>,
    ) -> CallToolResult {
        self.cad(move |a| assembly::geometry(a, p)).await
    }
    /// Mate, flush, insert, tangent, angle or motion between different part occurrences. Provide parents from root to immediate parent for nested occurrences. Reinspect indices after each edit.
    #[tool]
    async fn inventor_constrain_geometry(
        &self,
        Parameters(p): Parameters<assembly::Pair>,
    ) -> CallToolResult {
        self.cad(move |a| assembly::pair(a, p)).await
    }
    /// Mate or flush origin planes of two named top-level occurrences.
    #[tool]
    async fn inventor_constrain(
        &self,
        Parameters(p): Parameters<assembly::Constrain>,
    ) -> CallToolResult {
        self.cad(move |a| assembly::constrain(a, p)).await
    }
    /// Test unsuppressed assembly occurrences for interference. Up to 200 pairs.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_interference(&self, Parameters(p): Parameters<Target>) -> CallToolResult {
        self.cad(move |a| assembly::interference(a, p)).await
    }
    /// Read native parts-only or top-level structured BOM. Enables the requested view if disabled, which modifies the assembly.
    #[tool]
    async fn inventor_bom(&self, Parameters(p): Parameters<assembly::Bom>) -> CallToolResult {
        self.cad(move |a| assembly::bom(a, p)).await
    }
    /// Create a metric drawing from the default drawing template.
    #[tool]
    async fn inventor_new_drawing(&self) -> CallToolResult {
        self.cad(move |a| cad::summary(&cad::new_doc(a, cad::DRAWING)?))
            .await
    }
    /// Inspect drawing sheets, view names, indices, dimensions and positions.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_sheets(&self, Parameters(p): Parameters<Target>) -> CallToolResult {
        self.cad(move |a| drawing::sheets(a, p)).await
    }
    /// Add a landscape drawing sheet.
    #[tool]
    async fn inventor_add_sheet(
        &self,
        Parameters(p): Parameters<drawing::NewSheet>,
    ) -> CallToolResult {
        self.cad(move |a| drawing::new_sheet(a, p)).await
    }
    /// Activate a 1-based drawing sheet index.
    #[tool]
    async fn inventor_select_sheet(
        &self,
        Parameters(p): Parameters<drawing::SelectSheet>,
    ) -> CallToolResult {
        self.cad(move |a| drawing::select(a, p)).await
    }
    /// Place a base view of a visible saved model. Scale 0.5 means 1:2. Use active sheet name.
    #[tool]
    async fn inventor_base_view(&self, Parameters(p): Parameters<drawing::Base>) -> CallToolResult {
        self.cad(move |a| drawing::base(a, p)).await
    }
    /// Place a full-depth section or circular detail view from a parent on the active sheet. Coordinates and fence radius use sheet mm.
    #[tool]
    async fn inventor_derived_view(
        &self,
        Parameters(p): Parameters<drawing::DerivedView>,
    ) -> CallToolResult {
        self.cad(move |a| drawing::derived(a, p)).await
    }
    /// Plan aligned orthographic and optional isometric drawing views offline using sizes or a saved IPT/IAM and IDW/DWG sheet. Set first_angle explicitly. No edits.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_drawing_plan(
        &self,
        Parameters(p): Parameters<drawing::SheetPlan>,
    ) -> CallToolResult {
        self.sta(move || Ok(json(drawing::sheet_plan(p)?))).await
    }
    /// Preview or create aligned front, top, right and optional isometric views. Uses active sheet projection, existing content and title block. Rolls back if views overlap.
    #[tool]
    async fn inventor_layout_views(
        &self,
        Parameters(p): Parameters<drawing::PlaceViews>,
    ) -> CallToolResult {
        self.cad(move |a| drawing::place_views(a, p)).await
    }
    /// List active sheet dimension types, nominal values, units, attachment and tolerance. Use type and model_value as edit guards.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_drawing_dimensions(
        &self,
        Parameters(p): Parameters<drawing::DimensionList>,
    ) -> CallToolResult {
        self.cad(move |a| drawing::list_dimensions(a, p)).await
    }
    /// Preview or retrieve available model dimensions across selected views, default all. Optionally arrange the newly retrieved dimensions in one transaction.
    #[tool]
    async fn inventor_retrieve_dimensions(
        &self,
        Parameters(p): Parameters<drawing::Retrieve>,
    ) -> CallToolResult {
        self.cad(move |a| drawing::retrieve(a, p)).await
    }
    /// Set tolerances and precision for attached drawing dimensions in one transaction. Use mm for lengths and degrees for angles. No value overrides.
    #[tool]
    async fn inventor_dimension_tolerances(
        &self,
        Parameters(p): Parameters<drawing::DimensionEdits>,
    ) -> CallToolResult {
        self.cad(move |a| drawing::edit_dimensions(a, p)).await
    }
    /// Preview or create associative overall, arc radius, circle diameter and center dimensions across drawing views. Recheck skipped geometry and layout after committing.
    #[tool]
    async fn inventor_auto_dimension(
        &self,
        Parameters(p): Parameters<drawing::AutoDimension>,
    ) -> CallToolResult {
        self.motion_group(move |a| drawing::auto_dimension(a, p))
            .await
    }
    /// Preview or move active-sheet dimension text, general notes and leader notes around views, tables, annotations and keep-out areas. Strict mode rolls back unresolved placements.
    #[tool]
    async fn inventor_arrange_annotations(
        &self,
        Parameters(p): Parameters<drawing::ArrangeAnnotations>,
    ) -> CallToolResult {
        self.motion_group(move |a| drawing::arrange_annotations(a, p))
            .await
    }
    /// Inspect, preview or add native geometric tolerance frames with datum references and curve-associated leaders. Positions and tolerance values in mm.
    #[tool]
    async fn inventor_geometric_tolerances(
        &self,
        Parameters(p): Parameters<drawing::GeometricTolerances>,
    ) -> CallToolResult {
        self.motion_group(move |a| drawing::geometric_tolerances(a, p))
            .await
    }
    /// Inspect, preview or set native hole, shaft or paired fits such as H7, g6 and H7/g6. Use dimension indices, types and nominal mm from inventor_drawing_dimensions.
    #[tool]
    async fn inventor_dimension_fits(
        &self,
        Parameters(p): Parameters<drawing::DimensionFits>,
    ) -> CallToolResult {
        self.motion_group(move |a| drawing::dimension_fits(a, p))
            .await
    }
    /// Project a parent view to a sheet position.
    #[tool]
    async fn inventor_projected_view(
        &self,
        Parameters(p): Parameters<drawing::Project>,
    ) -> CallToolResult {
        self.cad(move |a| drawing::project(a, p, false)).await
    }
    /// Place a native parts list for an assembly view.
    #[tool]
    async fn inventor_parts_list(
        &self,
        Parameters(p): Parameters<drawing::Project>,
    ) -> CallToolResult {
        self.cad(move |a| drawing::project(a, p, true)).await
    }
    /// Place a plain text note on the active drawing sheet.
    #[tool]
    async fn inventor_note(&self, Parameters(p): Parameters<drawing::Note>) -> CallToolResult {
        self.cad(move |a| drawing::note(a, p)).await
    }
    /// List drawing curve indices and coordinates before dimensioning.
    #[tool(annotations(read_only_hint = true))]
    async fn inventor_curves(&self, Parameters(p): Parameters<drawing::Curves>) -> CallToolResult {
        self.cad(move |a| drawing::curves(a, p)).await
    }
    /// Add a native diameter or endpoint-to-endpoint linear dimension for a drawing curve.
    #[tool]
    async fn inventor_dimension(
        &self,
        Parameters(p): Parameters<drawing::Dimension>,
    ) -> CallToolResult {
        self.cad(move |a| drawing::dimension(a, p)).await
    }
    /// Fit the active view. Sets an isometric camera for parts and assemblies.
    #[tool]
    async fn inventor_fit(&self, Parameters(p): Parameters<Target>) -> CallToolResult {
        self.cad(move |a| output::fit(a, p)).await
    }
    /// Export to a fresh folder. Native format saves an unsaved document for the first time, otherwise produces a copy. Refresh ID afterwards.
    #[tool]
    async fn inventor_export(&self, Parameters(p): Parameters<Export>) -> CallToolResult {
        self.cad(move |a| output::export(a, p)).await
    }
    /// Export one document in multiple formats, stopping at the first error. Completed files are retained.
    #[tool]
    async fn inventor_batch_export(
        &self,
        Parameters(p): Parameters<output::Batch>,
    ) -> CallToolResult {
        self.cad(move |a| output::batch(a, p)).await
    }
}
#[tool_handler(router = self.tool_router)]
impl ServerHandler for Server {
    fn get_info(&self) -> ServerConfig {
        ServerConfig::new(ServerCapabilities::builder().enable_tools().build())
            .with_server_info(rmcp::model::Implementation::new(env!("CARGO_PKG_NAME"),env!("CARGO_PKG_VERSION"))).with_instructions("Use inventor_status, then inventor_inspect or inventor_documents. Use the exact document_id, refresh after native save or activation. All distances mm, angles degrees, drawing coordinates from lower left. Collections are 1-based; page offsets are 0-based. For 3D parts prefer inventor_validate_model then inventor_build_model with typed steps. For individual edits query part_tree and use geometry_version. Serialize calls. Only edit requested documents. Inspect after timeouts.")
    }
}
#[tokio::main(flavor = "current_thread")]
async fn main() -> Result<()> {
    let server = Server {
        tool_router: Server::tool_router(),
        busy: worker::Gate::default(),
        timeout: worker::timeout(
            std::env::var("INVENTOR_MCP_TIMEOUT_SECONDS")
                .ok()
                .as_deref(),
        )?,
        watcher: modeling::DesignWatcher::default(),
        spline_watcher: modeling::DesignWatcher::default(),
        frame_watcher: modeling::DesignWatcher::default(),
        rule_watcher: modeling::DesignWatcher::default(),
        gestures: modeling::GestureRecorder::default(),
    };
    if std::env::args_os()
        .nth(1)
        .is_some_and(|s| s == "--tools-json")
    {
        let mut tools = server.tool_router.list_all();
        tools.sort_by(|x, y| x.name.cmp(&y.name));
        println!("{}", serde_json::to_string_pretty(&tools)?);
        return Ok(());
    }
    let watcher = server.watcher.clone();
    let spline_watcher = server.spline_watcher.clone();
    let frame_watcher = server.frame_watcher.clone();
    let rule_watcher = server.rule_watcher.clone();
    let gestures = server.gestures.clone();
    let gate = server.busy.clone();
    let connection = server
        .serve(rmcp::transport::stdio())
        .await?
        .waiting()
        .await;
    gestures.request_stop();
    frame_watcher.request_stop();
    rule_watcher.request_stop();
    gate.drain().await;
    gestures.shutdown();
    frame_watcher.shutdown();
    rule_watcher.shutdown();
    spline_watcher.shutdown();
    watcher.shutdown();
    connection?;
    Ok(())
}
