#![recursion_limit = "512"]
//! Exercise the real stdio executable using the same requests a desktop client sends.
use serde_json::{Value, json};
use std::{
    io::{BufRead, BufReader, Write},
    process::{Child, ChildStdout, Command, Stdio},
};

struct Client {
    child: Child,
    out: BufReader<ChildStdout>,
    id: u64,
    record_new_parts: bool,
}
impl Drop for Client {
    fn drop(&mut self) {
        drop(self.child.stdin.take());
        let _ = self.child.wait();
    }
}
impl Client {
    fn new() -> Self {
        Self::with_keys(None)
    }
    fn with_keys(keys: Option<&std::path::Path>) -> Self {
        let mut cmd = Command::new(env!("CARGO_BIN_EXE_inventor2023-mcp"));
        if let Some(keys) = keys {
            cmd.env("INVENTOR_MCP_REFERENCE_DIR", keys)
                .env("INVENTOR_MCP_OUTPUT", keys);
        }
        let mut child = cmd
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let out = BufReader::new(child.stdout.take().unwrap());
        let mut c = Self {
            child,
            out,
            id: 0,
            record_new_parts: false,
        };
        let init=c.request("initialize",json!({"protocolVersion":"2025-06-18","capabilities":{},"clientInfo":{"name":"smoke","version":"1"}}));
        assert_eq!(init["result"]["serverInfo"]["name"], "inventor2023-mcp");
        writeln!(
            c.child.stdin.as_mut().unwrap(),
            "{}",
            json!({"jsonrpc":"2.0","method":"notifications/initialized"})
        )
        .unwrap();
        c
    }
    fn request(&mut self, method: &str, params: Value) -> Value {
        self.id += 1;
        writeln!(
            self.child.stdin.as_mut().unwrap(),
            "{}",
            json!({"jsonrpc":"2.0","id":self.id,"method":method,"params":params})
        )
        .unwrap();
        let mut buf = String::new();
        self.out.read_line(&mut buf).unwrap();
        let r: Value = serde_json::from_str(&buf).unwrap();
        assert_eq!(r["id"], self.id);
        r
    }
    fn call(&mut self, name: &str, args: Value) -> Value {
        self.request(
            "tools/call",
            json!({"name":format!("inventor_{name}"),"arguments":args}),
        )
    }
    fn ok(&mut self, name: &str, args: Value) -> Value {
        let created =
            self.record_new_parts && name == "build_model" && args.get("document_id").is_none();
        let r = self.call(name, args);
        assert!(
            r.get("error").is_none() && r["result"]["isError"] != true,
            "{name} {r}"
        );
        let reply: Value =
            serde_json::from_str(r["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
        if created {
            let doc = &reply["document"];
            assert!(
                doc["path"] == "" && matches!(doc["type"].as_str(), Some("part" | "sheet_metal")),
                "{doc}"
            );
            eprintln!("MCP_NEW_PART {doc}");
        }
        reply
    }
}
#[test]
fn sheet_edit_protocol_excludes_gap_measure_and_requires_a_version() {
    let mut c = Client::new();
    let list = c.request("tools/list", json!({}));
    let tools = list["result"]["tools"].as_array().unwrap();
    for (name, read_only) in [
        ("inventor_sheet_edits", true),
        ("inventor_sheet_edit", false),
    ] {
        let t = tools.iter().find(|t| t["name"] == name).unwrap();
        assert_eq!(t["annotations"]["readOnlyHint"] == true, read_only);
        let schema = &t["inputSchema"];
        assert_eq!(schema["additionalProperties"], false);
        let required = schema["required"].as_array().unwrap();
        assert!(required.contains(&json!("document_id")));
        for key in ["geometry_version", "edit"] {
            assert_eq!(required.contains(&json!(key)), !read_only);
        }
        if !read_only {
            let changes = schema["$defs"]["SheetChange"]["oneOf"].as_array().unwrap();
            assert_eq!(changes.len(), 3);
            for v in changes {
                assert_eq!(v["additionalProperties"], false);
                assert!(v["properties"].get("measure").is_none());
                assert!(
                    v["required"]
                        .as_array()
                        .unwrap()
                        .contains(&json!("feature"))
                );
            }
        }
    }
    for args in [
        json!({"document_id":"offline","edit":{"kind":"corner","feature":"Seam","gap_mm":1.5}}),
        json!({"document_id":"offline","geometry_version":"x","edit":{"kind":"corner","feature":"Seam","measure":"face_edge","gap_mm":1.5}}),
    ] {
        let r = c.call("sheet_edit", args);
        assert!(
            r["error"].is_object() || r["result"]["isError"] == true,
            "{r}"
        );
    }
}

#[test]
fn frame_link_protocol_separates_inspection_and_writes() {
    let mut c = Client::new();
    let out = c.request("tools/list", json!({}));
    for name in [
        "assembly_frame_link_plan",
        "assembly_frame_link_trial",
        "assembly_frame_link",
    ] {
        let t = out["result"]["tools"]
            .as_array()
            .unwrap()
            .iter()
            .find(|item| item["name"] == format!("inventor_{name}"))
            .unwrap();
        let plan = name.ends_with("_plan");
        assert_eq!(t["annotations"]["readOnlyHint"] == true, plan);
        let schema = &t["inputSchema"];
        assert_eq!(schema["additionalProperties"], false);
        let fields = schema["required"].as_array().unwrap();
        for required in ["action", "fingerprint"] {
            assert_eq!(fields.contains(&json!(required)), !plan);
        }
        for invalid in [
            json!({"document_id":"offline","prefix":"Rail","action":{"kind":"detach","force":true},"fingerprint":"x"}),
            json!({"document_id":"offline","prefix":"Rail","action":{"kind":"refresh","guide":{}}}),
            json!({"document_id":"offline","prefix":"Rail","action":{"kind":"place","part":"x.ipt"}}),
        ] {
            let r = c.call(name, invalid);
            assert!(
                r.get("error").is_some() || r["result"]["isError"] == true,
                "{r}"
            );
        }
    }
}

#[test]
fn frame_watch_schema_requires_the_flat_review_and_timing_fields() {
    let mut c = Client::new();
    let list = c.request("tools/list", json!({}));
    let tools = list["result"]["tools"].as_array().unwrap();
    let start: &[(&str, &str)] = &[
        ("document_id", "string"),
        ("prefix", "string"),
        ("record_sha256", "string"),
        ("interval_seconds", "integer"),
        ("duration_seconds", "integer"),
    ];
    let status: &[(&str, &str)] = &[];
    let stop: &[(&str, &str)] = &[("watch_id", "string")];
    for (name, fields, read_only) in [
        ("assembly_frame_watch", start, false),
        ("assembly_frame_watch_status", status, true),
        ("assembly_frame_watch_stop", stop, false),
    ] {
        let tool = tools
            .iter()
            .find(|tool| tool["name"] == format!("inventor_{name}"))
            .unwrap_or_else(|| panic!("Missing {name}"));
        assert_eq!(
            tool["annotations"]["readOnlyHint"] == true,
            read_only,
            "{name}"
        );
        let schema = &tool["inputSchema"];
        assert_eq!(schema["type"], "object");
        let properties = schema["properties"].as_object().unwrap();
        let required = schema["required"]
            .as_array()
            .map(Vec::as_slice)
            .unwrap_or_default();
        if name == "assembly_frame_watch" {
            assert_eq!(properties.len(), fields.len() + 1);
            let groups = &properties["additional_groups"];
            assert_eq!(groups["type"], "array");
            assert!(!required.contains(&json!("additional_groups")));
            let items = &groups["items"];
            let item = items["$ref"]
                .as_str()
                .map(|r| schema.pointer(r.strip_prefix('#').unwrap()).unwrap())
                .unwrap_or(items);
            assert_eq!(item["additionalProperties"], false);
            assert_eq!(item["required"].as_array().unwrap().len(), 2);
            for field in ["prefix", "record_sha256"] {
                assert!(item["required"].as_array().unwrap().contains(&json!(field)));
                assert_eq!(item["properties"][field]["type"], "string");
            }
        } else {
            assert_eq!(properties.len(), fields.len(), "{name}");
        }
        assert_eq!(required.len(), fields.len(), "{name}");
        if !fields.is_empty() {
            assert_eq!(schema["additionalProperties"], false, "{name}");
        }
        for &(field, kind) in fields {
            assert!(required.contains(&json!(field)), "{name} {field}");
            assert_eq!(properties[field]["type"], kind, "{name} {field}");
        }
    }
}

#[test]
fn frame_watch_idle_and_unknown_stop_need_no_desktop() {
    let mut c = Client::new();
    let status = "assembly_frame_watch_status";
    let stop = "assembly_frame_watch_stop";
    let idle = c.ok(status, json!({}));
    assert_eq!(idle["running"], false);
    assert_eq!(idle["phase"], "idle");
    assert!(idle.get("watch_id").is_none());
    let unknown = c.call(stop, json!({"watch_id":"a".repeat(64)}));
    assert_eq!(unknown["result"]["isError"], true, "{unknown}");
    let message = unknown["result"]["content"][0]["text"].as_str().unwrap();
    assert!(
        message.contains("watch") && !message.contains("deserialize"),
        "{message}"
    );
    for invalid in [
        json!({}),
        json!({"watch_id":42}),
        json!({"watch_id":"unknown","prefix":"Rail"}),
    ] {
        let r = c.call(stop, invalid);
        assert_eq!(r["result"]["isError"], true, "{r}");
        let message = r["result"]["content"][0]["text"].as_str().unwrap();
        assert!(message.contains("deserialize parameters"), "{r}");
    }
    assert_eq!(c.ok(status, json!({})), idle);
}

#[test]
fn frame_watch_rejects_invalid_requests_before_connecting() {
    let mut c = Client::new();
    let base = json!({
        "document_id":"offline", "prefix":"Rail", "record_sha256":"ab".repeat(32),
        "interval_seconds":5, "duration_seconds":601
    });
    // Never submit the complete, valid request in this offline test.
    let mut reject = |params: Value, reason: &str| {
        let r = c.call("assembly_frame_watch", params);
        assert_eq!(r["result"]["isError"], true, "{r}");
        let message = r["result"]["content"][0]["text"].as_str().unwrap();
        assert!(message.contains(reason), "Expected {reason}: {r}");
    };
    for field in base.as_object().unwrap().keys() {
        let mut missing = base.clone();
        missing.as_object_mut().unwrap().remove(field);
        reject(missing, "missing field");
    }
    for (field, value, reason) in [
        (
            "additional_groups",
            json!([{"prefix":"B"}]),
            "missing field",
        ),
        (
            "additional_groups",
            json!([{"prefix":"RAIL", "record_sha256":"aa".repeat(32)}]),
            "Duplicate watch prefix",
        ),
        (
            "additional_groups",
            json!([{"prefix":"B", "record_sha256":"zz".repeat(32)}]),
            "record_sha256",
        ),
        (
            "additional_groups",
            json!(vec![
                json!({"prefix":"B","record_sha256":"ff".repeat(32)});
                8
            ]),
            "at most eight",
        ),
        ("interval_seconds", json!(2.5), "deserialize parameters"),
        ("duration_seconds", json!("30"), "deserialize parameters"),
        ("record_sha256", json!(null), "deserialize parameters"),
        ("save", json!(true), "unknown field"),
        ("action", json!({"kind":"detach"}), "unknown field"),
        ("prefix", json!("Rail/1"), "prefix"),
        ("prefix", json!("x".repeat(81)), "prefix"),
        ("record_sha256", json!("a".repeat(63)), "record_sha256"),
        ("record_sha256", json!("A".repeat(64)), "record_sha256"),
        ("record_sha256", json!("g".repeat(64)), "record_sha256"),
        ("interval_seconds", json!(1), "interval"),
        ("interval_seconds", json!(301), "interval"),
        ("interval_seconds", json!(u64::MAX), "interval"),
        (
            "duration_seconds",
            json!(10),
            "more than two polling intervals",
        ),
        ("duration_seconds", json!(86401), "duration"),
    ] {
        let mut invalid = base.clone();
        invalid[field] = value;
        reject(invalid, reason);
    }
    let state = c.ok("assembly_frame_watch_status", json!({}));
    assert_eq!(state["running"], false);
    assert_eq!(state["phase"], "idle");
}

#[test]
fn part_guide_operations_require_an_owner_and_are_separate_from_hole_patterns() {
    let mut c = Client::new();
    let tools = c.request("tools/list", json!({}));
    let guide = json!({"sketch":"Guide","curves":[{"kind":"line","index":1}],"locations":{"kind":"equal","count":3}});
    for name in [
        "assembly_frame_link_plan",
        "assembly_frame_link_trial",
        "assembly_frame_link",
        "assembly_path_frames",
        "assembly_pattern_edit_plan",
    ] {
        let t = tools["result"]["tools"]
            .as_array()
            .unwrap()
            .iter()
            .find(|item| item["name"] == format!("inventor_{name}"))
            .unwrap();
        let schema = &t["inputSchema"];
        if name == "assembly_pattern_edit_plan" {
            for k in [
                "part_sketch",
                "place_from_part",
                "attach_from_part",
                "place_from_nested_part",
                "attach_from_nested_part",
            ] {
                assert!(!schema.to_string().contains(k));
            }
            continue;
        }
        let frame = name == "assembly_path_frames";
        let plan = name.ends_with("_plan");
        assert_eq!(t["annotations"]["readOnlyHint"] == true, frame || plan);
        let def = if frame { "FrameSource" } else { "LinkAction" };
        let variants = schema["$defs"][def]["oneOf"].as_array().unwrap();
        for kind in if frame {
            &["part_sketch"][..]
        } else {
            &["place_from_part", "attach_from_part"][..]
        } {
            let variant = variants
                .iter()
                .find(|v| v["properties"]["kind"]["const"] == *kind)
                .unwrap();
            assert_eq!(variant["additionalProperties"], false);
            assert_eq!(variant["properties"]["occurrence"]["type"], "string");
            assert!(variant["properties"].get("path").is_none());
            let required = variant["required"].as_array().unwrap();
            assert!(required.contains(&json!("occurrence")));
            assert_eq!(
                required.contains(&json!("part")),
                *kind == "place_from_part"
            );
            let mut spec = json!({"kind":kind,"guide":guide});
            if *kind == "place_from_part" {
                spec["part"] = json!("Stock.ipt");
            }
            let mut request = if frame {
                spec["document_id"] = json!("offline");
                json!({"source":spec})
            } else {
                json!({"document_id":"offline","prefix":"Rail","action":spec})
            };
            if !plan && !frame {
                request["fingerprint"] = json!("x");
            }
            // Reject missing selectors during deserialization, before opening an IAM.
            let r = c.call(name, request);
            assert_eq!(r["result"]["isError"], true, "{r}");
            let text = r["result"]["content"][0]["text"].as_str().unwrap();
            assert!(
                text.contains("deserialize parameters") && text.contains("occurrence"),
                "{r}"
            );
        }
    }
}

#[test]
fn nested_part_guides_require_a_path_array_and_preserve_top_level_selectors() {
    let mut c = Client::new();
    let list = c.request("tools/list", json!({}));
    let tools = list["result"]["tools"].as_array().unwrap();
    let guide = json!({
        "sketch":"Guide", "curves":[{"kind":"line","index":1}],
        "locations":{"kind":"equal","count":3}
    });
    for name in [
        "assembly_path_frames",
        "assembly_frame_link_plan",
        "assembly_frame_link_trial",
        "assembly_frame_link",
    ] {
        let frame = name == "assembly_path_frames";
        let tool = tools
            .iter()
            .find(|tool| tool["name"] == format!("inventor_{name}"))
            .unwrap();
        let def = if frame { "FrameSource" } else { "LinkAction" };
        let variants = tool["inputSchema"]["$defs"][def]["oneOf"]
            .as_array()
            .unwrap();
        let kinds: &[(&str, &str)] = if frame {
            &[("nested_part_sketch", "part_sketch")]
        } else {
            &[
                ("place_from_nested_part", "place_from_part"),
                ("attach_from_nested_part", "attach_from_part"),
            ]
        };
        for &(kind, top_level) in kinds {
            let variant = variants
                .iter()
                .find(|v| v["properties"]["kind"]["const"] == kind)
                .unwrap_or_else(|| panic!("Missing {kind} in {name}"));
            assert_eq!(variant["additionalProperties"], false);
            let props = variant["properties"].as_object().unwrap();
            assert_eq!(props["path"]["type"], "array");
            assert_eq!(props["path"]["items"]["type"], "string");
            assert_eq!(props["guide"]["$ref"], "#/$defs/GuidePath");
            assert!(!props.contains_key("occurrence"));
            let mut spec = json!({"kind":kind,"path":["Rail-A","Slide"],"guide":guide});
            if frame {
                spec["document_id"] = json!("offline");
                assert_eq!(props["document_id"]["type"], "string");
            } else if kind == "place_from_nested_part" {
                spec["part"] = json!("Stock.ipt");
                assert_eq!(props["part"]["type"], "string");
            }
            let fields = spec.as_object().unwrap();
            let required = variant["required"].as_array().unwrap();
            assert_eq!(props.len(), fields.len(), "{name} {kind}");
            assert_eq!(required.len(), fields.len(), "{name} {kind}");
            let mut reject = |invalid: Value, reason: &str| {
                let mut request = if frame {
                    json!({"source":invalid})
                } else {
                    json!({"document_id":"offline","prefix":"Rail","action":invalid})
                };
                if !frame && name != "assembly_frame_link_plan" {
                    request["fingerprint"] = json!("a".repeat(64));
                }
                let r = c.call(name, request);
                assert_eq!(r["result"]["isError"], true, "{name} {kind}: {r}");
                let text = r["result"]["content"][0]["text"].as_str().unwrap();
                assert!(
                    text.contains("deserialize parameters") && text.contains(reason),
                    "{name} {kind}: {r}"
                );
            };
            // Only send structurally invalid variants. Path depth and occurrence
            // resolution require a live IAM and are outside this protocol test.
            for field in fields.keys() {
                assert!(props.contains_key(field) && required.contains(&json!(field)));
                let mut missing = spec.clone();
                missing.as_object_mut().unwrap().remove(field);
                reject(missing, "missing field");
            }
            for path in [
                json!("Rail-A/Slide"),
                json!(["Rail-A", 1]),
                json!([["Rail-A"], "Slide"]),
            ] {
                let mut invalid = spec.clone();
                invalid["path"] = path;
                reject(invalid, "invalid type");
            }
            let mut mixed = spec.clone();
            mixed["occurrence"] = json!("Slide");
            reject(mixed, "unknown field");
            if kind == "attach_from_nested_part" {
                let mut attach = spec.clone();
                attach["part"] = json!("Stock.ipt");
                reject(attach, "unknown field");
            }
            let mut legacy = spec;
            legacy["kind"] = json!(top_level);
            let path = legacy.as_object_mut().unwrap().remove("path").unwrap();
            legacy["occurrence"] = path;
            reject(legacy, "invalid type");
        }
    }
}

fn plate() -> Value {
    json!({"length_mm":150,"width_mm":100,"thickness_mm":10,"hole_diameter_mm":6.5,"edge_mm":15,"corner_radius_mm":3})
}

#[test]
fn stdio() {
    let mut c = Client::new();
    let list = c.request("tools/list", json!({}));
    let tools = list["result"]["tools"].as_array().unwrap();
    assert!(tools.len() >= 330);
    for key in [
        "plate",
        "new_assembly",
        "new_drawing",
        "auto_dimension",
        "arrange_annotations",
        "dimension_fits",
        "geometric_tolerances",
        "repair_projection",
        "copy_feature",
        "rebind_ifeature",
        "ifeature_inputs",
        "visual_trace",
        "part_impact",
        "set_length",
        "sheet_metal",
        "bom",
        "export",
        "capture",
        "batch_export",
        "assembly_cut_trial",
        "assembly_pattern_edit_plan",
        "assembly_pattern_edit_trial",
        "assembly_pattern_edit",
        "assembly_locator_plan",
        "assembly_hole_clearance",
        "assembly_path_frames",
        "assembly_frame_link_plan",
        "assembly_frame_link_trial",
        "assembly_frame_link",
        "assembly_frame_watch",
        "assembly_frame_watch_status",
        "assembly_frame_watch_stop",
        "assembly_frame_placement_plan",
        "assembly_frame_placement_trial",
        "assembly_frame_placement",
        "assembly_sweep_audit",
        "assembly_sweep_variant_layout",
        "assembly_sweep_variant_plan",
        "assembly_sweep_variant_trial",
        "assembly_sweep_variant",
        "assembly_sweep_variant_audit",
        "assembly_motion_plan",
        "assembly_motion_trial",
        "assembly_motion",
        "assembly_datums",
        "assembly_hole_group_sync_plan",
        "assembly_hole_group_sync_trial",
        "assembly_hole_group_sync",
        "assembly_hole_groups_plan",
        "assembly_hole_groups_trial",
        "assembly_hole_groups",
        "assembly_branch_plan",
        "assembly_branch_trial",
        "assembly_branch_export",
        "assembly_branch_audit",
        "assembly_motion_group_plan",
        "assembly_motion_group_trial",
        "assembly_motion_group",
        "thread_runs",
        "thread_engagement_segments",
        "taper_thread_profile",
        "taper_hole_profile",
        "spatial_repair_plan",
        "repair_spatial_path",
        "trim_plan",
        "probe_trim",
        "bend_plan",
        "mark_styles",
        "bend_part",
        "mark",
        "decal",
        "client_feature",
        "client_feature_plan",
        "client_feature_check",
        "client_feature_edit",
        "snap_fit_check",
        "snap_fit_path",
        "core_cavity",
    ] {
        assert!(tools.iter().any(|v| v["name"] == format!("inventor_{key}")));
    }
    for t in tools {
        assert_eq!(t["inputSchema"]["type"], "object");
    }
    let v = c.ok("plan_plate", plate());
    assert_eq!(v["hole_centers_mm"][2], json!([135.0, 85.0]));
    let mut bad = plate();
    bad["edge_mm"] = json!(1);
    let r = c.call("plan_plate", bad);
    assert_eq!(r["result"]["isError"], true);
    let invalid = c.call("plate", json!({"length_mm":10,"extra":true}));
    assert!(invalid.get("error").is_some() || invalid["result"]["isError"] == true);
    let status = c.ok("status", json!({}));
    if status["connected"] == false {
        assert_eq!(c.call("inspect", json!({}))["result"]["isError"], true);
    }
}

#[test]
#[ignore = "Requires locally installed Inventor 2023 metric templates and Apprentice"]
fn templates() {
    let mut c = Client::new();
    let root = std::env::var("INVENTOR_TEST_TEMPLATES").unwrap_or_else(|_| {
        r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Templates\en-US\Metric".into()
    });
    for (name, kind) in [
        ("Standard (mm).ipt", "part"),
        ("Standard (mm).iam", "assembly"),
        ("ISO.idw", "drawing"),
        ("Sheet Metal (mm).ipt", "sheet_metal"),
    ] {
        let path = std::path::Path::new(&root).join(name);
        let before = std::fs::read(&path).unwrap();
        let r = c.ok("read_file", json!({"path":path}));
        assert_eq!(r["type"], kind, "{r}");
        assert!(before == std::fs::read(&path).unwrap());
        if kind == "drawing" {
            assert!(r["sheets"].as_u64().unwrap() > 0);
        }
    }
}

#[test]
#[ignore = "Requires a licensed, idle Inventor 2023. Creates new test documents and exports; leaves them open."]
fn live_design() {
    clean_session();
    scenario_design();
}
fn clean_session() {
    let mut c = Client::new();
    let status = c.ok("status", json!({}));
    assert_eq!(status["ready"], true, "{status}");
    assert_eq!(
        status["visible_documents"], 0,
        "Use a clean Inventor session"
    );
}
fn scenario_design() {
    let mut c = Client::new();
    let part = c.ok("plate", plate());
    let pid = &part["document"]["document_id"];
    let params = c.ok("parameters", json!({"document_id":pid}));
    let width = params["parameters"]
        .as_array()
        .unwrap()
        .iter()
        .find(|r| r["name"] == "MCP_Width")
        .unwrap();
    c.ok("set_length",json!({"document_id":pid,"name":"MCP_Width","expected_expression":width["expression"],"value_mm":105}));
    c.ok("fit", json!({"document_id":pid}));
    let img = c.call("capture", json!({"document_id":pid}));
    assert_eq!(img["result"]["content"][0]["mimeType"], "image/png");
    let saved = c.ok(
        "batch_export",
        json!({"document_id":pid,"name":"McpPlate","formats":["ipt","step","png"]}),
    );
    check_outputs(&saved, &["ipt", "step", "png"]);
    // SaveAs changes the native document ID. Always use the ID returned by export.
    let source = &saved["outputs"][0]["document"]["document_id"];
    let before = c.ok("mass_properties", json!({"document_id":source}));
    let reimported = c.ok(
        "build_model",
        json!({"steps":[{"op":"import_step","input":{
            "path":saved["outputs"][1]["path"],"linked":false,"include_surfaces":false
        }}]}),
    );
    assert_eq!(
        reimported["result"]["steps"][0]["linked"], false,
        "{reimported}"
    );
    let key = &reimported["document"]["document_id"];
    let bodies = c.ok("part_tree", json!({"document_id":key,"group":"bodies"}));
    assert_eq!(bodies["total"], 1, "{bodies}");
    assert_eq!(bodies["items"][0]["solid"], true, "{bodies}");
    let after = c.ok("mass_properties", json!({"document_id":key}));
    for metric in ["volume_mm3", "area_mm2"] {
        let expected = before[metric].as_f64().unwrap();
        let actual = after[metric].as_f64().unwrap();
        assert!(
            expected > 0. && (actual - expected).abs() <= expected * 1e-5,
            "STEP {metric}: {actual} vs {expected}"
        );
    }
    for i in 0..3 {
        let delta =
            after["center_mm"][i].as_f64().unwrap() - before["center_mm"][i].as_f64().unwrap();
        assert!(
            delta.abs() <= 0.01,
            "STEP center axis {i} changed by {delta} mm"
        );
    }
    let component_path = saved["outputs"][0]["path"].clone();
    let assembly = c.ok("new_assembly", json!({}));
    let aid = &assembly["document_id"];
    for z in [0, 30] {
        c.ok("place",json!({"document_id":aid,"path":saved["outputs"][0]["path"],"x_mm":0,"y_mm":0,"z_mm":z,"grounded":z==0}));
    }
    let occ = c.ok("occurrences", json!({"document_id":aid}));
    let free = c.ok(
        "occurrence_freedom",
        json!({"document_id":aid,"occurrence":occ["occurrences"][1]["name"]}),
    );
    assert_eq!(free["translations"], 3);
    assert_eq!(free["rotations"], 3);
    let pick=c.ok("occurrence_geometry",json!({"document_id":aid,"occurrence":occ["occurrences"][0]["name"],"body":1,"kind":"face"}));
    assert!(pick["total"].as_u64().unwrap() >= 6);
    c.ok("constrain",json!({"document_id":aid,"occurrence_a":occ["occurrences"][0]["name"],"plane_a":"xy","occurrence_b":occ["occurrences"][1]["name"],"plane_b":"xy","relation":"flush","offset_mm":30}));
    let constrained = c.ok(
        "occurrence_freedom",
        json!({"document_id":aid,"occurrence":occ["occurrences"][1]["name"]}),
    );
    assert_eq!(constrained["translations"], 2);
    assert_eq!(constrained["rotations"], 1);
    assert_eq!(c.ok("interference", json!({"document_id":aid}))["total"], 0);
    assert_eq!(
        c.ok("bom", json!({"document_id":aid,"parts_only":true}))["total"],
        1
    );
    let workbook = c.ok("bom_workbook", json!({"document_id":aid,"parts_only":true}));
    assert_eq!(workbook["row_count"], 1);
    assert!(
        std::fs::read(workbook["file"].as_str().unwrap())
            .unwrap()
            .starts_with(b"PK")
    );
    let participants = occ["occurrences"].as_array().unwrap();
    let mut cut = json!({"name":"MountHoles","participants":[participants[0]["name"]],"direction":[0,0,1],"x_direction":[1,0,0],
        "origin_mm":[0,0,-1],"profile":{"kind":"drill","centers_mm":[[40,40],[80,40]],"diameter_mm":6.}});
    let plan = c.ok(
        "assembly_cut_plan",
        json!({"source":{"document_id":aid},"cut":cut}),
    );
    assert_eq!(
        plan["excluded_intersections"],
        json!([participants[1]["name"]])
    );
    assert_eq!(plan["can_apply"], true, "{plan}");
    assert_eq!(
        c.call(
            "assembly_cut",
            json!({"document_id":aid,"cut":cut,"fingerprint":"stale"})
        )["result"]["isError"],
        true
    );
    let drilled = c.ok(
        "assembly_cut",
        json!({"document_id":aid,"cut":cut,"fingerprint":plan["fingerprint"]}),
    );
    let removed = drilled["result"]["removed_mm3"].as_f64().unwrap();
    assert!(
        (removed - 180. * std::f64::consts::PI).abs() < 0.5,
        "{drilled}"
    );
    let source_file = std::fs::read(component_path.as_str().unwrap()).unwrap();
    let occurrence = &participants[0]["name"];
    let faces = c.ok(
        "assembly_cut_faces",
        json!({"source":{"document_id":aid},"occurrence":occurrence,"body":1}),
    );
    let wall = faces["items"]
        .as_array()
        .unwrap()
        .iter()
        .find(|v| {
            let b = &v["thread_band"];
            b["inward"] == true
                && b["diameter_mm"]
                    .as_f64()
                    .is_some_and(|d| (d - 6.).abs() < 1e-6)
                && b["ends_mm"][0][0]
                    .as_f64()
                    .is_some_and(|x| (x - 40.).abs() < 1e-5)
        })
        .expect("Assembly hole wall");
    let thread = json!({"name":"WallThread","occurrence":occurrence,"body":1,"face":wall["index"],"geometry_version":faces["geometry_version"],
        "standard":"ISO Metric profile","designation":"M6x1","class":"6H","internal":true,"left_handed":true,"start_edge":1,"offset_mm":1,"depth_mm":7});
    let request = json!({"source":{"document_id":aid},"thread":thread});
    let preview = c.ok("assembly_thread_plan", request.clone());
    assert_eq!(preview["can_apply"], true, "{preview}");
    let args = json!({"document_id":aid,"thread":thread,"fingerprint":preview["fingerprint"]});
    let mut stale = args.clone();
    stale["thread"]["start_edge"] = json!(2);
    assert_eq!(
        c.call("assembly_thread_trial", stale)["result"]["isError"],
        true
    );
    let trial = c.ok("assembly_thread_trial", args.clone());
    assert_eq!(trial["rollback_verified"], true);
    assert_eq!(
        c.ok("assembly_thread_plan", request)["fingerprint"],
        preview["fingerprint"]
    );
    let done = c.ok("assembly_thread", args);
    for v in [&trial, &done] {
        assert_eq!(v["result"]["participant"], *occurrence);
        assert_eq!(v["result"]["run"]["right_handed"], false);
        assert_eq!(v["result"]["unchanged_part_volumes"], 2);
        assert!((v["result"]["verified_pitch_mm"].as_f64().unwrap() - 1.).abs() < 1e-6);
    }
    assert_eq!(
        source_file,
        std::fs::read(component_path.as_str().unwrap()).unwrap()
    );
    cut["profile"] = json!({"kind":"polygon","vertices_mm":[[100,50],[110,50],[110,60],[100,60]]});
    cut["name"] = json!("Pocket");
    cut["depth_mm"] = json!(6.);
    let plan = c.ok(
        "assembly_cut_plan",
        json!({"source":{"document_id":aid},"cut":cut}),
    );
    let pocket = c.ok(
        "assembly_cut",
        json!({"document_id":aid,"cut":cut,"fingerprint":plan["fingerprint"]}),
    );
    assert!(
        (pocket["result"]["removed_mm3"].as_f64().unwrap() - 500.).abs() < 0.5,
        "{pocket}"
    );
    cut["profile"] = json!({"kind":"contours","loops_mm":[
        [[25,65],[45,65],[45,75],[35,75],[35,85],[25,85]],
        [[28,68],[32,68],[32,72],[28,72]],
        [[60,65],[70,65],[70,75],[60,75]]
    ]});
    cut["name"] = json!("TwinPocket");
    let plan = c.ok(
        "assembly_cut_plan",
        json!({"source":{"document_id":aid},"cut":cut}),
    );
    assert_eq!(plan["region_plan"]["area_mm2"], 384.);
    let twin = c.ok(
        "assembly_cut",
        json!({"document_id":aid,"cut":cut,"fingerprint":plan["fingerprint"]}),
    );
    assert!(
        (twin["result"]["removed_mm3"].as_f64().unwrap() - 1920.).abs() < 0.5,
        "{twin}"
    );
    cut["origin_mm"] = json!([0., 0., 0.]);
    for (name, x, depth, recess, coefficient) in [
        (
            "Counterbore",
            82.,
            None,
            json!({"kind":"counterbore","diameter_mm":8.,"depth_mm":2.}),
            64.,
        ),
        (
            "Countersink",
            100.,
            Some(8.),
            json!({"kind":"countersink","diameter_mm":8.,"angle_deg":90.}),
            32. + 32. / 3.,
        ),
        (
            "Spotface",
            118.,
            Some(6.),
            json!({"kind":"spotface","diameter_mm":8.,"depth_mm":0.5}),
            30.,
        ),
    ] {
        cut["name"] = json!(name);
        cut["depth_mm"] = json!(depth);
        cut["profile"] =
            json!({"kind":"drill","centers_mm":[[x,76.]],"diameter_mm":4.,"recess":recess});
        let plan = c.ok(
            "assembly_cut_plan",
            json!({"source":{"document_id":aid},"cut":cut}),
        );
        assert_eq!(plan["can_apply"], true, "{plan}");
        let expected = coefficient * std::f64::consts::PI;
        let interval = &plan["estimated_removed_mm3"];
        assert!(
            interval[0].as_f64().unwrap() < expected && interval[1].as_f64().unwrap() > expected,
            "{plan}"
        );
        let done = c.ok(
            "assembly_cut",
            json!({"document_id":aid,"cut":cut,"fingerprint":plan["fingerprint"]}),
        );
        assert!(
            (done["result"]["removed_mm3"].as_f64().unwrap() - expected).abs() < 0.2,
            "{done}"
        );
        assert_eq!(
            done["result"]["recess_parameters"]
                .as_object()
                .unwrap()
                .len(),
            2
        );
    }

    cut["name"] = json!("PointedBlind");
    cut["depth_mm"] = json!(7.);
    cut["profile"] = json!({"kind":"drill","diameter_mm":4.,"centers_mm":[[120.,35.]],"tip_deg":90.,"minimum_floor_mm":1.2});
    let blocked = c.ok(
        "assembly_cut_plan",
        json!({"source":{"document_id":aid},"cut":cut}),
    );
    assert_eq!(blocked["all_targets_hit"], true);
    assert_eq!(blocked["can_apply"], false);
    assert_eq!(blocked["unconfirmed_bottoms"], json!([1]));
    assert_eq!(
        c.call(
            "assembly_cut",
            json!({"document_id":aid,"cut":cut,"fingerprint":blocked["fingerprint"]})
        )["result"]["isError"],
        true
    );
    cut["profile"]["minimum_floor_mm"] = json!(0.5);
    let safe = c.ok(
        "assembly_cut_plan",
        json!({"source":{"document_id":aid},"cut":cut}),
    );
    assert_eq!(safe["floor_requirement_met"], true, "{safe}");
    assert_eq!(safe["can_apply"], true);
    let drilled = c.ok(
        "assembly_cut",
        json!({"document_id":aid,"cut":cut,"fingerprint":safe["fingerprint"]}),
    );
    let end = &drilled["result"]["blind_end"];
    assert!((end["tip_deg"].as_f64().unwrap() - 90.).abs() < 1e-6);
    assert_eq!(end["depth_mm"], 7.);
    let vol = drilled["result"]["removed_mm3"].as_f64().unwrap();
    assert!(
        (vol - 92. * std::f64::consts::PI / 3.).abs() < 0.2,
        "{drilled}"
    );
    // The lower face of the elevated occurrence limits two cuts in the first.
    for (name, profile, mm3) in [
        (
            "StopHole",
            json!({"kind":"drill","centers_mm":[[90.,23.]],"diameter_mm":4.}),
            40. * std::f64::consts::PI,
        ),
        (
            "StopCut",
            json!({"kind":"polygon","vertices_mm":[[55.,21.],[60.,21.],[60.,25.],[55.,25.]]}),
            200.,
        ),
    ] {
        let stop = &participants[1]["name"];
        let faces = c.ok(
            "assembly_cut_faces",
            json!({"source":{"document_id":aid},"occurrence":stop,"body":1}),
        );
        let plane = faces["items"]
            .as_array()
            .unwrap()
            .iter()
            .find(|f| {
                f["eligible"] == true
                    && f["normal"][2].as_f64().unwrap().abs() > 0.9999
                    && (f["plane_point_mm"][2].as_f64().unwrap() - 30.).abs() < 1e-6
            })
            .unwrap();
        let spec = json!({"name":name,"participants":[participants[0]["name"]],"origin_mm":[0,0,-1],"direction":[0,0,1],"x_direction":[1,0,0],
            "to_face":{"occurrence":stop,"body":1,"face":plane["index"],"geometry_version":faces["geometry_version"]},"profile":profile});
        let plan = c.ok(
            "assembly_cut_plan",
            json!({"source":{"document_id":aid},"cut":spec}),
        );
        assert_eq!(plan["can_apply"], true, "{plan}");
        let done = c.ok(
            "assembly_cut",
            json!({"document_id":aid,"cut":spec,"fingerprint":plan["fingerprint"]}),
        );
        assert_eq!(&done["result"]["termination"]["occurrence"], stop);
        assert!(
            (done["result"]["removed_mm3"].as_f64().unwrap() - mm3).abs() < 0.2,
            "{done}"
        );
    }
    for (name, profile, pattern, volume) in [
        (
            "LocatorsSeed",
            json!({"kind":"drill","centers_mm":[[65.,92.]],"diameter_mm":2.}),
            json!({"name":"Locators","layout":{"kind":"sketch","points_mm":[[65,92],[70,90],[77,93],[86,90]]},"suppress":[2]}),
            30. * std::f64::consts::PI,
        ),
        (
            "RouteSeed",
            json!({"kind":"drill","centers_mm":[[94.,92.]],"diameter_mm":2.}),
            json!({"name":"Route","layout":{"kind":"along_polyline","points_mm":[[94,92],[106,92],[106,85]],"stations_mm":[6,12,19]}}),
            40. * std::f64::consts::PI,
        ),
        (
            "GridSeed",
            json!({"kind":"drill","centers_mm":[[24.,22.]],"diameter_mm":2.}),
            json!({"name":"MountGrid","layout":{"kind":"rectangular","columns":3,"rows":2,"column_spacing_mm":8.,"row_spacing_mm":7.},"suppress":[5]}),
            50. * std::f64::consts::PI,
        ),
        (
            "RingSeed",
            json!({"kind":"drill","centers_mm":[[76.,55.]],"diameter_mm":2.}),
            json!({"name":"FastenerRing","layout":{"kind":"circular","center_mm":[70.,55.],"count":4,"step_deg":-90.}}),
            40. * std::f64::consts::PI,
        ),
        (
            "MirrorSeed",
            json!({"kind":"polygon","vertices_mm":[[115.,48.],[118.,48.],[118.,51.],[115.,51.]]}),
            json!({"name":"MirrorCut","layout":{"kind":"mirror","point_mm":[124.,0.],"axis_angle_deg":90.}}),
            180.,
        ),
    ] {
        let spec = json!({"name":name,"participants":[participants[0]["name"]],"origin_mm":[0,0,-1],"direction":[0,0,1],"x_direction":[1,0,0],"profile":profile,"pattern":pattern});
        let plan = c.ok(
            "assembly_cut_plan",
            json!({"source":{"document_id":aid},"cut":spec}),
        );
        assert_eq!(plan["can_apply"], true, "{plan}");
        let args = json!({"document_id":aid,"cut":spec,"fingerprint":plan["fingerprint"]});
        let trial = c.ok("assembly_cut_trial", args.clone());
        assert_eq!(trial["rollback_verified"], true);
        assert_eq!(trial["committed"], false);
        assert!((trial["result"]["removed_mm3"].as_f64().unwrap() - volume).abs() < 0.2);
        assert_eq!(trial["result"]["pattern"]["name"], pattern["name"]);
        let done = c.ok("assembly_cut", args);
        assert_eq!(done["result"]["pattern"]["name"], pattern["name"]);
        assert_eq!(
            done["result"]["pattern"]["active_count"],
            plan["pattern"]["active_count"]
        );
        assert!(
            (done["result"]["removed_mm3"].as_f64().unwrap() - volume).abs() < 0.2,
            "{done}"
        );
        assert!(
            done["result"]["participants"][0]["copies_removed_mm3"]
                .as_f64()
                .unwrap()
                > 0.
        );
    }
    for (name, profile) in [
        (
            "MetricTapped",
            json!({"kind":"drill","centers_mm":[[106.,35.]],"tap":{"standard":"ISO Metric profile","designation":"M6x1","class":"6H"}}),
        ),
        (
            "PartialMetric",
            json!({"kind":"drill","centers_mm":[[106.,65.]],"tap":{"standard":"ISO Metric profile","designation":"M6x1","class":"6H","thread_depth_mm":6.}}),
        ),
        (
            "ClearanceM6",
            json!({"kind":"drill","centers_mm":[[136.,35.]],"clearance":{"standard":"ISO","fastener":"Countersunk Flat Head Screw ISO 2009/7046","size":"M6","fit":"normal"}}),
        ),
    ] {
        let spec = json!({"name":name,"participants":[participants[0]["name"]],"origin_mm":[0,0,0],"direction":[0,0,1],"x_direction":[1,0,0],"profile":profile});
        let plan = c.ok(
            "assembly_cut_plan",
            json!({"source":{"document_id":aid},"cut":spec}),
        );
        assert_eq!(plan["can_apply"], true, "{plan}");
        if name == "PartialMetric" {
            let review = &plan["thread_engagement"];
            assert_eq!(review["partial_depth_ok"], true, "{plan}");
            assert!((review["continuous_mm"][0].as_f64().unwrap() - 10.).abs() < 1e-5);
            let mut excessive = spec.clone();
            excessive["profile"]["tap"]["thread_depth_mm"] = json!(11.);
            let rejected = c.ok(
                "assembly_cut_plan",
                json!({"source":{"document_id":aid},"cut":excessive}),
            );
            assert_eq!(rejected["can_apply"], false);
            assert_eq!(
                rejected["thread_engagement"]["unconfirmed_profiles"],
                json!([1])
            );
            assert_eq!(
                c.call(
                    "assembly_cut",
                    json!({"document_id":aid,"cut":excessive,"fingerprint":rejected["fingerprint"]})
                )["result"]["isError"],
                true
            );
        }
        if name == "MetricTapped" {
            assert_eq!(plan["bore"]["diameter_source"], "assembly_setting");
        }
        let d = plan["bore"]["diameter_mm"].as_f64().unwrap();
        let done = c.ok(
            "assembly_cut",
            json!({"document_id":aid,"cut":spec,"fingerprint":plan["fingerprint"]}),
        );
        if name == "PartialMetric" {
            assert!(
                (done["result"]["verified_thread_depth_mm"].as_f64().unwrap() - 6.).abs() < 1e-6
            );
        }
        assert!((done["result"]["verified_cylinder_mm"].as_f64().unwrap() - d).abs() < 1e-5);
        assert!(
            (done["result"]["removed_mm3"].as_f64().unwrap() - 2.5 * std::f64::consts::PI * d * d)
                .abs()
                < 0.2,
            "{done}"
        );
    }
    for (i, (standard, designation)) in [("NPT", "1/16"), ("ISO Taper Internal", "Rc 1/16")]
        .into_iter()
        .enumerate()
    {
        let spec = json!({"name":format!("PipeTap{i}"),"participants":[participants[0]["name"]],"origin_mm":[0,0,0],"direction":[0,0,1],"x_direction":[1,0,0],
            "profile":{"kind":"drill","centers_mm":[[55.+14.*i as f64,39.]],"tap":{"standard":standard,"designation":designation,"left_handed":i==1,"tapered":true}}});
        let request = json!({"source":{"document_id":aid},"cut":spec});
        let plan = c.ok("assembly_cut_plan", request.clone());
        assert_eq!(plan["can_apply"], true, "{plan}");
        assert_eq!(plan["volume_basis"], "native_taper_profile");
        let args = json!({"document_id":aid,"cut":spec,"fingerprint":plan["fingerprint"]});
        let mut stale = args.clone();
        stale["cut"]["profile"]["tap"]["left_handed"] = json!(i == 0);
        assert_eq!(
            c.call("assembly_cut_trial", stale)["result"]["isError"],
            true
        );
        let trial = c.ok("assembly_cut_trial", args.clone());
        assert_eq!(trial["rollback_verified"], true);
        assert_eq!(trial["committed"], false);
        assert!(trial["result"].get("geometry_version").is_none());
        assert_eq!(
            c.ok("assembly_cut_plan", request)["fingerprint"],
            plan["fingerprint"]
        );
        let done = c.ok("assembly_cut", args);
        let read = &done["result"]["verified_taper"];
        assert_eq!(read["right_handed"], i == 0);
        assert_eq!(read["designation"], designation);
        assert!(!read["side_faces"].as_array().unwrap().is_empty());
        assert_eq!(trial["result"]["verified_taper"], *read);
        assert!(
            (trial["result"]["removed_mm3"].as_f64().unwrap()
                - done["result"]["removed_mm3"].as_f64().unwrap())
            .abs()
                < 1e-4
        );
    }
    let original = std::fs::read(component_path.as_str().unwrap()).unwrap();
    for (name, x, profile, expected) in [
        (
            "HalfTurn",
            34,
            json!({"kind":"revolve","loops_mm":[[[0,0],[4,0],[4,2],[0,2]]],"angle_deg":180}),
            8. * std::f64::consts::PI,
        ),
        (
            "BentPocket",
            46,
            json!({"kind":"sweep","loops_mm":[[[-0.5,-0.5],[0.5,-0.5],[0.5,0.5],[-0.5,0.5]]],
            "segments":[{"kind":"line","length_mm":2},{"kind":"arc","angle_deg":90,"radius_mm":2},{"kind":"line","length_mm":3}]}),
            5. + std::f64::consts::PI,
        ),
    ] {
        let cut = json!({"name":name,"participants":[participants[0]["name"]],"origin_mm":[x,90,10],"direction":[0,0,-1],"x_direction":[1,0,0],"profile":profile});
        let request = json!({"source":{"document_id":aid},"cut":cut});
        let plan = c.ok("assembly_cut_plan", request.clone());
        assert_eq!(plan["can_apply"], true, "{plan}");
        let args = json!({"document_id":aid,"cut":cut,"fingerprint":plan["fingerprint"]});
        let mut stale = args.clone();
        stale["cut"]["origin_mm"][0] = json!(x + 1);
        assert_eq!(
            c.call("assembly_cut_trial", stale)["result"]["isError"],
            true
        );
        let trial = c.ok("assembly_cut_trial", args.clone());
        assert_eq!(trial["rollback_verified"], true);
        assert_eq!(
            c.ok("assembly_cut_plan", request)["fingerprint"],
            plan["fingerprint"]
        );
        for outcome in [trial, c.ok("assembly_cut", args)] {
            let read = &outcome["result"];
            assert_eq!(read["travel"]["kind"], profile["kind"]);
            assert!(
                (read["removed_mm3"].as_f64().unwrap() - expected).abs() < 0.02,
                "{read}"
            );
        }
        assert_eq!(
            original,
            std::fs::read(component_path.as_str().unwrap()).unwrap()
        );
    }
    scenario_assembly_finishes(&mut c, aid, &participants[1]["name"]);
    assert_eq!(
        source_file,
        std::fs::read(component_path.as_str().unwrap()).unwrap()
    );
    let saved = c.ok(
        "export",
        json!({"document_id":aid,"name":"McpAssembly","format":"iam"}),
    );
    let drawing = c.ok("new_drawing", json!({}));
    let did = &drawing["document_id"];
    let sheet = c.ok("sheets", json!({"document_id":did}));
    let name = &sheet["active"];
    c.ok("base_view",json!({"document_id":did,"sheet":name,"model_id":saved["document"]["document_id"],"x_mm":70,"y_mm":70,"scale":0.5,"orientation":"front","shaded":false}));
    c.ok(
        "projected_view",
        json!({"document_id":did,"sheet":name,"view_index":1,"x_mm":70,"y_mm":145}),
    );
    c.ok(
        "note",
        json!({"document_id":did,"sheet":name,"x_mm":20,"y_mm":20,"text":"MCP integration sample"}),
    );
    c.ok("derived_view",json!({"document_id":did,"sheet":name,"view_index":1,"position_mm":[175,70],"scale":0.5,"view":{"kind":"section","path_mm":[[70,45],[70,95]]}}));
    let views = c.ok(
        "batch_export",
        json!({"document_id":did,"name":"McpDrawing","formats":["idw","pdf"]}),
    );
    check_outputs(&views, &["idw", "pdf"]);
    let links=c.ok("file_dependencies",json!({"document_id":views["outputs"][0]["document"]["document_id"],"focus":component_path}));
    assert!(
        links["counts"]["consumers"].as_u64().unwrap() >= 2,
        "{links}"
    );
    assert_eq!(links["cycle_count"], 0);
    let parent = c.ok("activate", json!({"document_id":source}));
    let rejected=c.call("derive",json!({"document_id":parent["document_id"],"input":{"path":saved["path"],"style":"merged"}}));
    assert_eq!(rejected["result"]["isError"], true);
    assert!(
        rejected["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("Circular file reference"),
        "{rejected}"
    );
    let unchanged = c.ok(
        "mass_properties",
        json!({"document_id":parent["document_id"]}),
    );
    assert!(
        (before["volume_mm3"].as_f64().unwrap() - unchanged["volume_mm3"].as_f64().unwrap()).abs()
            < 0.01
    );
    let sheet = c.ok(
        "sheet_metal",
        json!({"length_mm":100,"width_mm":50,"thickness_mm":2}),
    );
    let sid = &sheet["document"]["document_id"];
    c.ok("unfold", json!({"document_id":sid}));
    let rules = c.ok("sheet_rules", json!({"document_id":sid}));
    assert!((rules["thickness_mm"].as_f64().unwrap() - 2.).abs() < 0.001);
    let bends = c.ok("flat_bends", json!({"document_id":sid}));
    assert_eq!(bends["total_results"], 0);
    let flat = c.ok(
        "export",
        json!({"document_id":sid,"name":"McpFlat","format":"dxf"}),
    );
    check_outputs(&json!({"outputs":[flat]}), &["dxf"]);
    nested_design(&mut c, &component_path);
}

fn rejected(c: &mut Client, steps: Value, reason: &str) {
    let r = c.call("validate_model", json!({"steps":steps}));
    assert_eq!(r["result"]["isError"], true, "{r}");
    let text = r["result"]["content"][0]["text"].as_str().unwrap();
    assert!(text.contains(reason), "{text}");
}
#[test]
fn recipes() {
    let mut c = Client::new();
    for name in [
        "thread_cut",
        "datums",
        "reference_frame",
        "axis_plane",
        "spatial_frame",
        "spatial_curves",
        "spatial_ellipses",
        "spatial_elliptical_arcs",
        "spatial_joints",
        "spatial_repair",
        "spatial_fit_splines",
        "spatial_control_loops",
        "planar_splines",
        "tangent_conics",
        "mirrored_ovals",
        "nurbs_edits",
        "handle_freedom",
        "fit_handles",
        "fit_stations",
        "fit_loops",
        "fit_split",
        "control_knots",
        "split_seam",
        "staggered_seams",
        "fillet_support",
        "annular_fillet",
        "arc_fillet",
        "hemisphere_fillet",
        "torus_fillet",
        "trimmed_torus",
        "mixed_fillet",
        "curved_legs",
        "quarter_round",
        "ellipse_round",
        "conical_fillet",
        "patch_cylinders",
        "patch_regions",
        "patch_rings",
        "cap_plate",
        "bridge_sheets",
        "spatial_spline",
        "constrained_plate",
        "angular_bracket",
        "tangent_slot",
        "ellipse_ring",
        "elliptical_arch",
        "driven_sector",
        "sector",
        "helix_path",
        "periodic_paths",
        "endpoint_edits",
        "trim_span",
        "ellipse_trim",
        "linked_ellipse",
        "curve_slices",
        "sketch_array",
        "flange",
        "pulley",
        "transition",
        "spring",
        "tube_bend",
        "slotted_plate",
        "arc_array",
        "sheet_channel",
        "sheet_transition",
        "sheet_corner_blank",
        "bend_part",
        "mark_plate",
        "feature_group",
        "mold_pair",
        "gap_repair",
        "linked_section",
        "housing",
        "boolean",
    ] {
        let plan: Value =
            serde_json::from_slice(&std::fs::read(format!("examples/{name}.json")).unwrap())
                .unwrap();
        let n = plan["steps"].as_array().unwrap().len();
        let v = c.ok("validate_model", plan);
        assert_eq!(v["valid"], true);
        assert_eq!(v["steps"], n);
        assert_eq!(v["existing_references"], json!([]));
    }
}
#[test]
fn dependency_and_geometry_checks() {
    let mut c = Client::new();
    let s = json!({"op":"sketch","input":{"name":"S","plane":"XY","entities":[{"kind":"circle","center":[0,0],"diameter_mm":10}]}});
    rejected(&mut c, json!([s, s]), "Duplicate sketch");
    rejected(
        &mut c,
        json!([{"op":"extrude","input":{"name":"F","sketch":"Missing","operation":"join","direction":"positive","distance_mm":5}}]),
        "Unknown sketch",
    );
    rejected(
        &mut c,
        json!([s,{"op":"extrude","input":{"name":"F","sketch":"S","operation":"cut","direction":"positive","distance_mm":5,"through_all":true}}]),
        "exactly one",
    );
    rejected(
        &mut c,
        json!([{"op":"sketch","input":{"name":"S","plane":"XY","entities":[{"kind":"polygon","points":[[0,0],[10,10],[0,10],[10,0]]}]}}]),
        "Self-intersecting",
    );
    rejected(
        &mut c,
        json!([{"op":"path_3d","input":{"name":"P","curve":"arc","points_mm":[[0,0,0],[1,1,1],[2,2,2]]}}]),
        "collinear",
    );
    rejected(
        &mut c,
        json!([{"op":"hole","input":{"name":"H","plane":"XY","centers_mm":[[0,0]],"direction":"positive","diameter_mm":10,"recess":{"kind":"counterbore","diameter_mm":6,"depth_mm":3}}}]),
        "Recess diameter",
    );
    rejected(
        &mut c,
        json!([{"op":"combine","input":{"name":"Both","base":2,"tools":[2],"operation":"cut","keep_tools":false}}]),
        "Base must not",
    );
    rejected(
        &mut c,
        json!([{"op":"finish_edges","input":{"name":"Test","body":1,"kind":"fillet","edges":[1,1],"size_mm":1}}]),
        "Duplicate index",
    );
    rejected(
        &mut c,
        json!([{"op":"work_geometry","input":{"kind":"fixed_plane","name":"P","origin_mm":[0,0,0],"x_direction":[1,0,0],"y_direction":[1,0,0]}}]),
        "perpendicular",
    );
    rejected(
        &mut c,
        json!([{"op":"extrude","input":{"unknown":3}}]),
        "Step 1",
    );
    rejected(
        &mut c,
        json!([{"op":"open","input":{"path":"arbitrary.ipt"}}]),
        "Step 1",
    );
    rejected(&mut c, json!([]), "1-128");
}
#[test]
fn native_feature_browser_and_recipe_paths() {
    let mut c = Client::new();
    let tools = c.request("tools/list", json!({}));
    let impact = tools["result"]["tools"]
        .as_array()
        .unwrap()
        .iter()
        .find(|t| t["name"] == "inventor_part_impact")
        .unwrap();
    let schema = &impact["inputSchema"];
    assert!(
        schema["properties"]["browser_paths"]
            .to_string()
            .contains("boolean")
    );
    assert!(
        !schema["required"]
            .as_array()
            .unwrap()
            .contains(&json!("browser_paths"))
    );
    let recipe: Value =
        serde_json::from_str(include_str!("../examples/feature_inputs.json")).unwrap();
    let pilot = c.ok("recipe_impact", json!({"recipe":recipe,"step":3}));
    assert_eq!(pilot["downstream_paths"], json!([[3, 4], [3, 5], [3, 6]]));
    for index in [3, 4, 5] {
        assert_eq!(pilot["steps"][index]["direct_inputs"], json!([3]));
    }
    let loft = c.ok("recipe_impact", json!({"recipe":recipe,"step":12}));
    assert_eq!(
        loft["upstream_paths"],
        json!([[9, 11, 12], [10, 12], [11, 12]])
    );
    let sweep = c.ok("recipe_impact", json!({"recipe":recipe,"step":15}));
    assert_eq!(sweep["upstream_paths"], json!([[13, 15], [14, 15]]));
}

#[test]
fn ifeature_limits_and_rebind_contracts() {
    let mut c = Client::new();
    let list = c.request("tools/list", json!({}));
    let tools = list["result"]["tools"].as_array().unwrap();
    for (name, required, optional) in [
        (
            "inventor_ifeature_inputs",
            &["document_id", "path"][..],
            &["row", "offset", "row_offset", "dimensions"][..],
        ),
        (
            "inventor_rebind_ifeature",
            &[
                "document_id",
                "geometry_version",
                "feature",
                "path",
                "sha256",
                "support",
            ],
            &[
                "origin_mm",
                "row",
                "expected_member",
                "fingerprint",
                "commit",
            ],
        ),
    ] {
        let schema = &tools.iter().find(|t| t["name"] == name).unwrap()["inputSchema"];
        assert_eq!(schema["additionalProperties"], false);
        let fields = schema["required"].as_array().unwrap();
        for k in required.iter().chain(optional) {
            assert!(schema["properties"].get(k).is_some());
            assert_eq!(fields.contains(&json!(k)), required.contains(k));
        }
    }
    let args = json!({"document_id":"part","geometry_version":"v","feature":"Slot",
        "path":"C:/demo/Slot.ide","sha256":"0".repeat(64),"support":{"kind":"plane","name":"XY"},"commit":true});
    let rejected = c.request(
        "tools/call",
        json!({"name":"inventor_rebind_ifeature","arguments":args}),
    );
    assert_eq!(rejected["result"]["isError"], true);
    assert!(rejected.to_string().contains("fingerprint"));
}

#[test]
fn projection_copy_trace_and_impact_contracts() {
    let mut c = Client::new();
    let response = c.request("tools/list", json!({}));
    let tools = response["result"]["tools"].as_array().unwrap();
    let schema = |name: &str| &tools.iter().find(|t| t["name"] == name).unwrap()["inputSchema"];
    for (name, required, optional) in [
        (
            "inventor_repair_projection",
            &["assembly", "candidates"][..],
            &["expected_edges", "export", "fingerprint"][..],
        ),
        (
            "inventor_copy_feature",
            &["document_id", "geometry_version", "feature", "change"],
            &["fingerprint", "commit"],
        ),
        (
            "inventor_visual_trace",
            &["before", "after", "checkpoints"],
            &["options", "max_error_px", "max_samples"],
        ),
        (
            "inventor_part_impact",
            &["document_id", "name", "group"],
            &["consumed_inputs", "browser_paths"],
        ),
    ] {
        let input = schema(name);
        for field in required.iter().chain(optional) {
            assert!(
                input["properties"].get(field).is_some(),
                "{name} missing {field}"
            );
            assert_eq!(
                input["required"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .any(|v| v == field),
                required.contains(field),
                "{name} {field}"
            );
        }
        assert_eq!(input["additionalProperties"], false, "{name}");
    }
}
#[test]
fn schema_and_tool_contract() {
    let mut c = Client::new();
    let response = c.request("tools/list", json!({}));
    let tools = response["result"]["tools"].as_array().unwrap();
    let mut names = std::collections::HashSet::new();
    for tool in tools {
        let name = tool["name"].as_str().unwrap();
        assert!(names.insert(name));
        assert!(name.len() <= 64);
        let schema = &tool["inputSchema"];
        assert_eq!(schema["type"], "object");
        assert!(!tool["description"].as_str().unwrap().is_empty());
        fn check_ref(root: &Value, v: &Value) {
            if let Some(r) = v["$ref"].as_str() {
                assert!(root.pointer(r.strip_prefix('#').unwrap()).is_some(), "{r}");
            }
            if let Some(obj) = v.as_object() {
                for value in obj.values() {
                    check_ref(root, value);
                }
            }
            if let Some(arr) = v.as_array() {
                for item in arr {
                    check_ref(root, item);
                }
            }
        }
        check_ref(schema, schema);
    }
    let r = c.call(
        "build_model",
        json!({"steps":[{"op":"sketch","input":{"name":"Invalid","plane":"XY","entities":[]}}]}),
    );
    let msg = r["result"]["content"][0]["text"].as_str().unwrap();
    assert!(
        msg.contains("Step 1"),
        "Must validate before connecting to the editor: {msg}"
    );
}
#[test]
#[ignore = "Requires a licensed idle 2023 session. Creates new IPTs without saving."]
fn live_modeling() {
    clean_session();
    scenario_modeling();
}

// Keep the complete live_modeling sequence above. These entry points let a
// failed scenario be reproduced in isolation using the very same assertions.
mod live_case {
    use super::*;

    macro_rules! cases {
        ($($scenario:ident),+ $(,)?) => {$(
            #[test]
            #[ignore = "Requires a licensed idle Inventor 2023 session. Run one case at a time."]
            fn $scenario() {
                clean_session();
                let mut client = Client::new();
                client.record_new_parts = true;
                super::$scenario(&mut client);
            }
        )+};
    }
    cases!(
        scenario_trim_span,
        scenario_linked_ellipse,
        scenario_trim_ellipse,
        scenario_open_ellipse_trim,
        scenario_open_trims,
        scenario_planar_splines,
        scenario_shared_control_joint,
        scenario_conic_tangency,
        scenario_mirrored_ovals,
        scenario_patch_regions,
        scenario_patch_cylinders,
        scenario_support_limits,
        scenario_annular_fillet,
        scenario_arc_fillet,
        scenario_rolling_fillet,
        scenario_mixed_fillet,
        scenario_curved_legs,
        scenario_quarter_round,
        scenario_ellipse_round,
        scenario_trimmed_torus,
        scenario_conical_fillet,
        scenario_multi_patch,
        scenario_caps,
        scenario_bridge_patch,
        scenario_matched_seams,
        scenario_split_seam,
        scenario_driven_sector,
    );
}

fn scenario_sheet_finishes(c: &mut Client, key: &Value) {
    let corners = |c: &mut Client| {
        let r = c.ok(
            "select_geometry",
            json!({"source":{"document_id":key},"body":1,"selection":"edges","geometry":"line"}),
        );
        let mut ids = Vec::new();
        for item in r["items"].as_array().unwrap() {
            let center = &item["bounds_center_mm"];
            let z = center[2].as_f64().unwrap().abs();
            if (z - 1.).abs() < 0.001 {
                ids.push(item["index"].as_i64().unwrap());
            }
        }
        ids
    };
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":key}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let version = |c: &mut Client| {
        c.ok("part_tree", json!({"document_id":key,"group":"bodies"}))["geometry_version"].clone()
    };
    let before = volume(c);
    assert!((before - 8000.).abs() < 0.01);
    let ids = corners(c);
    assert_eq!(ids.len(), 4);
    let round = json!({"name":"TwoRadii","feature":{"kind":"corner_round","body":1,"groups":[
        {"edges":[ids[0]],"radius_mm":4.},{"edges":[ids[1]],"radius_mm":6.}
    ]}});
    let prior = version(c);
    // A valid first step and an impossible edge index must roll back as a unit.
    let failed=c.call("build_model",json!({"document_id":key,"geometry_version":prior,"steps":[
        {"op":"sheet_feature","input":round},{"op":"sheet_feature","input":{"name":"MissingEdge","feature":{
        "kind":"corner_chamfer","body":1,"bevel":{"kind":"distance","edges":[99999],"distance_mm":3.}}}}]}));
    assert_eq!(failed["result"]["isError"], true);
    assert!(
        failed["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("Step 2"),
        "{failed}"
    );
    assert!((volume(c) - before).abs() < 0.01);
    assert_eq!(corners(c), ids);
    let refresh = version(c);
    let input = json!({"document_id":key,"geometry_version":refresh,"input":round});
    let edited = c.ok("sheet_feature", input.clone());
    assert_eq!(edited["committed"], true);
    let rounded = before - 2. * (1. - std::f64::consts::PI / 4.) * (16. + 36.);
    assert!((volume(c) - rounded).abs() < 0.01);
    assert_eq!(c.call("sheet_feature", input)["result"]["isError"], true);
    // Each fillet adds two straight tangent edges. Keep only original corners.
    let edges = c.ok(
        "select_geometry",
        json!({"source":{"document_id":key},"body":1,"selection":"edges","geometry":"line"}),
    );
    let original = edges["items"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|e| {
            let v = &e["bounds_center_mm"];
            let (x, y, z) = (
                v[0].as_f64().unwrap(),
                v[1].as_f64().unwrap(),
                v[2].as_f64().unwrap(),
            );
            x.abs().min((x - 80.).abs()) < 0.001
                && y.abs().min((y - 50.).abs()) < 0.001
                && (z.abs() - 1.).abs() < 0.001
        })
        .map(|e| e["index"].clone())
        .collect::<Vec<_>>();
    assert_eq!(original.len(), 2);
    let current = version(c);
    let beveled=c.ok("sheet_feature",json!({"document_id":key,"geometry_version":current,"input":{"name":"CornerBreak",
       "feature":{"kind":"corner_chamfer","body":1,"bevel":{"kind":"distance","edges":original,"distance_mm":3}}}}));
    assert_eq!(beveled["committed"], true);
    assert!((volume(c) - (rounded - 18.)).abs() < 0.01);
}

fn scenario_modeling() {
    let mut c = Client::new();
    scenario_part_specialties(&mut c);
    scenario_trim_span(&mut c);
    scenario_linked_ellipse(&mut c);
    scenario_trim_ellipse(&mut c);
    scenario_open_ellipse_trim(&mut c);
    scenario_open_trims(&mut c);
    scenario_planar_splines(&mut c);
    scenario_conic_tangency(&mut c);
    scenario_mirrored_ovals(&mut c);
    let mut profile = json!({"mode":"new_part","vertices_mm":[[0,1],[20,1],[20,11],[0,11]],
        "additional_loops_mm":[[[5,3],[15,3],[15,9],[5,9]]],"depth_mm":5});
    for expected in [700., 840. * std::f64::consts::PI] {
        let result = c.ok("profile", profile.clone());
        let measured = c.ok(
            "mass_properties",
            json!({"document_id":result["document"]["document_id"]}),
        );
        assert!(
            (measured["volume_mm3"].as_f64().unwrap() - expected).abs() < 0.01,
            "{measured}"
        );
        profile["depth_mm"] = Value::Null;
        profile["angle_deg"] = json!(180);
    }
    scenario_patch_regions(&mut c);
    scenario_patch_cylinders(&mut c);
    scenario_support_limits(&mut c);
    scenario_annular_fillet(&mut c);
    scenario_arc_fillet(&mut c);
    scenario_rolling_fillet(&mut c);
    scenario_mixed_fillet(&mut c);
    scenario_curved_legs(&mut c);
    scenario_quarter_round(&mut c);
    scenario_ellipse_round(&mut c);
    scenario_trimmed_torus(&mut c);
    scenario_conical_fillet(&mut c);
    scenario_multi_patch(&mut c);
    scenario_caps(&mut c);
    scenario_bridge_patch(&mut c);
    scenario_matched_seams(&mut c);
    scenario_split_seam(&mut c);
    let sheets = c.ok("build_model", sheet_pair());
    let key = &sheets["document"]["document_id"];
    let gaps=c.ok("surface_gaps",json!({"source":{"document_id":key},"first":{"work_surface":1,"body":1},"second":{"work_surface":2,"body":1},"tolerance_mm":0.01}));
    assert_eq!(gaps["total"], 1, "{gaps}");
    let seam = &gaps["candidates"][0];
    let mut edit = auto_stitch();
    edit["fit"]["seams"] = json!([[[1, seam["first"]], [2, seam["second"]]]]);
    edit["fit"]["require_solid"] = json!(true);
    let fail = c.call("surface", json!({"document_id":key,"input":{"edit":edit}}));
    assert!(
        fail["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("did not close into a solid"),
        "{fail}"
    );
    edit["fit"]["require_solid"] = json!(false);
    let res = c.ok("surface", json!({"document_id":key,"input":{"edit":edit}}));
    assert_eq!(res["committed"], true);
    let joined = &res["result"]["steps"][0];
    assert_eq!(joined["solid"], false);
    assert!(
        (joined["tolerance_used_mm"].as_f64().unwrap() - 0.001).abs() < 1e-6,
        "{res}"
    );
    scenario_driven_sector(&mut c);
    for name in [
        "constrained_plate",
        "angular_bracket",
        "tangent_slot",
        "ellipse_ring",
        "elliptical_arch",
        "sector",
        "thread_cut",
        "datums",
        "sketch_array",
        "pulley",
        "tube_bend",
        "spring",
        "transition",
        "slotted_plate",
        "flange",
        "arc_array",
        "sheet_channel",
        "sheet_transition",
        "sheet_corner_blank",
        "gap_repair",
        "linked_section",
        "housing",
        "boolean",
    ] {
        let p: Value =
            serde_json::from_slice(&std::fs::read(format!("examples/{name}.json")).unwrap())
                .unwrap();
        let result = c.ok("build_model", p);
        assert_eq!(result["committed"], true);
        let key = &result["document"]["document_id"];
        let solids = c.ok("part_tree", json!({"document_id":key,"group":"bodies"}));
        assert_eq!(
            solids["total"],
            if name == "boolean" { 2 } else { 1 },
            "{name} {solids}"
        );
        assert_eq!(solids["items"][0]["solid"], true);
        let properties = c.ok("mass_properties", json!({"document_id":key}));
        assert!(properties["volume_mm3"].as_f64().unwrap() > 0.);
        if name == "sector" {
            let expected = std::f64::consts::PI * (400. - 100.) * 8. * 110. / 360.;
            assert!((properties["volume_mm3"].as_f64().unwrap() - expected).abs() < 0.1);
            assert_eq!(result["result"]["steps"][1]["total_deg"], 110.);
            let source = json!({"kind":"active","document_id":key,"feature":"RingSector_Primary","opposite_feature":"RingSector_Opposite"});
            let preview = c.ok(
                "revolution_plan",
                json!({"source":source,"angles_deg":[20,120]}),
            );
            assert_eq!(preview["editable"], true, "{preview}");
            let mut edit = json!({"document_id":key,"geometry_version":preview["source"]["geometry_version"],"edit":{"action":"revolution_angles","feature":"RingSector_Primary","opposite_feature":"RingSector_Opposite","angles_deg":[20,119],"fingerprint":preview["fingerprint"]}});
            assert_eq!(
                c.call("feature_history", edit.clone())["result"]["isError"],
                true
            );
            edit["edit"]["angles_deg"] = json!([20, 120]);
            let changed = c.ok("feature_history", edit.clone());
            assert_eq!(changed["committed"], true);
            assert_eq!(c.call("feature_history", edit)["result"]["isError"], true);
            let measured = c.ok("mass_properties", json!({"document_id":key}));
            assert!(
                (measured["volume_mm3"].as_f64().unwrap() - expected * 140. / 110.).abs() < 0.1
            );
            let reverse = c.ok(
                "revolution_plan",
                json!({"source":source,"angles_deg":[80,30]}),
            );
            assert_eq!(reverse["write_order"], json!(["opposite", "primary"]));
            c.ok("feature_history",json!({"document_id":key,"geometry_version":reverse["source"]["geometry_version"],"edit":{"action":"revolution_angles","feature":"RingSector_Primary","opposite_feature":"RingSector_Opposite","angles_deg":[80,30],"fingerprint":reverse["fingerprint"]}}));
            let original = c.ok("mass_properties", json!({"document_id":key}));
            assert!((original["volume_mm3"].as_f64().unwrap() - expected).abs() < 0.1);
            let faces = c.ok(
                "geometry",
                json!({"document_id":key,"body":1,"selection":"faces"}),
            );
            let find = |radius: f64| {
                faces["items"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .find(|f| {
                        f["type"] == "cylinder"
                            && (f["radius_mm"].as_f64().unwrap() - radius).abs() < 1e-5
                    })
                    .unwrap()["index"]
                    .clone()
            };
            let (first, second) = (find(10.), find(20.));
            let plan = c.ok(
                "mid_surface_plan",
                json!({"source":{"document_id":key},"body":1,"first":first,"second":second}),
            );
            assert!((plan["middle_radius_mm"].as_f64().unwrap() - 15.).abs() < 1e-5);
            let mid=c.ok("surface",json!({"document_id":key,"geometry_version":plan["geometry_version"],
                "input":{"edit":{"action":"mid_surface","name":"Neutral","body":1,"first":first,"second":second}}}));
            assert_eq!(mid["committed"], true);
            let measured = c.ok(
                "probe_face",
                json!({"source":{"document_id":key},"target":{"work_surface":1,"body":1},"face":1}),
            );
            assert_eq!(measured["type"], "cylinder");
            assert!(
                measured["principal_radius_mm"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .filter_map(Value::as_f64)
                    .any(|r| (r.abs() - 15.).abs() < 1e-5),
                "{measured}"
            );
            let after = c.ok("mass_properties", json!({"document_id":key}));
            assert!((after["volume_mm3"].as_f64().unwrap() - expected).abs() < 0.1);
        }
        if name == "elliptical_arch" {
            let sketch = &result["result"]["steps"][0];
            assert_eq!(sketch["initial_dof"], 0);
            assert_eq!(sketch["constraint_status"], 51713);
            let par = &sketch["dimensions"][1];
            assert_eq!(par["name"], "ArchDim_2");
            let volume = |b: f64| 6. * (480. + 10. * b * std::f64::consts::PI);
            assert!((properties["volume_mm3"].as_f64().unwrap() - volume(10.)).abs() < 0.1);
            let req = json!({"document_id":key,"sketch":"ArchProfile"});
            let before = c.ok("inspect_freedom", req.clone());
            c.ok("set_length",json!({"document_id":key,"name":par["name"],"expected_expression":par["expression"],"value_mm":14}));
            let after = c.ok("inspect_freedom", req);
            assert_ne!(before["fingerprint"], after["fingerprint"]);
            for (state, b) in [(&before, 10.), (&after, 14.)] {
                let report = &state["analysis"];
                assert_eq!(report["degrees_of_freedom"], 0, "{state}");
                let contacts = report["contacts"].as_array().unwrap();
                assert_eq!(contacts.len(), 2);
                assert!(contacts.iter().all(|v| v["shared_point"].is_number()));
                let arc = &report["ellipse_geometry"][0]["arc"];
                assert!((arc["midpoint_mm"][1].as_f64().unwrap() - b).abs() < 1e-5);
                assert!((arc["sweep_parameter_deg"].as_f64().unwrap().abs() - 180.).abs() < 1e-5);
            }
            let updated = c.ok("mass_properties", json!({"document_id":key}));
            assert!((updated["volume_mm3"].as_f64().unwrap() - volume(14.)).abs() < 0.1);
        }
        if name == "ellipse_ring" {
            let sketch = &result["result"]["steps"][0];
            assert_eq!(sketch["initial_dof"], 2);
            assert_eq!(sketch["constraint_status"], 51713);
            let dims = &sketch["dimensions"];
            assert_eq!(dims[0]["name"], "OvalDim_1");
            assert_eq!(dims[2]["name"], "OvalDim_3");
            let volume = |a: f64| 6. * std::f64::consts::PI * (a * 12. - 60.);
            assert!((properties["volume_mm3"].as_f64().unwrap() - volume(20.)).abs() < 0.1);
            let req = json!({"document_id":key,"sketch":"OvalSection"});
            let before = c.ok("inspect_freedom", req.clone());
            assert_eq!(before["analysis"]["degrees_of_freedom"], 0, "{before}");
            assert_eq!(
                before["network"]["construction_lines"]
                    .as_array()
                    .unwrap()
                    .len(),
                2
            );
            c.ok("set_expressions",json!({"document_id":key,"edits":[
               {"name":"OvalDim_1","expected_expression":dims[0]["expression"],"expression":"24 mm"},
               {"name":"OvalDim_3","expected_expression":dims[2]["expression"],"expression":"55 deg"}]}));
            let after = c.ok("inspect_freedom", req);
            assert_ne!(before["fingerprint"], after["fingerprint"]);
            assert_eq!(after["analysis"]["degrees_of_freedom"], 0, "{after}");
            for i in 0..2 {
                assert!(
                    (after["network"]["ellipses"][i]["rotation_deg"]
                        .as_f64()
                        .unwrap()
                        - 55.)
                        .abs()
                        < 1e-5
                );
            }
            let updated = c.ok("mass_properties", json!({"document_id":key}));
            assert!((updated["volume_mm3"].as_f64().unwrap() - volume(24.)).abs() < 0.1);
        }
        if name == "tangent_slot" {
            let sketch = &result["result"]["steps"][0];
            assert_eq!(sketch["constraint_status"], 51713);
            assert_eq!(sketch["initial_dof"], 0);
            let arc = &sketch["dimensions"][1];
            assert_eq!(arc["name"], "SlotDim_2");
            let volume = |r: f64| 6. * (80. * r + std::f64::consts::PI * r * r);
            assert!((properties["volume_mm3"].as_f64().unwrap() - volume(5.)).abs() < 0.1);
            let input = json!({"document_id":key,"sketch":"SlotSection"});
            let before = c.ok("inspect_freedom", input.clone());
            assert_eq!(before["analysis"]["degrees_of_freedom"], 0, "{before}");
            assert_eq!(before["analysis"]["contacts"].as_array().unwrap().len(), 4);
            c.ok("set_expressions",json!({"document_id":key,"edits":[{"name":arc["name"],"expected_expression":arc["expression"],"expression":"18.84955592153876 mm"}]}));
            let after = c.ok("inspect_freedom", input);
            assert_ne!(before["fingerprint"], after["fingerprint"]);
            assert_eq!(after["analysis"]["degrees_of_freedom"], 0, "{after}");
            for i in 0..2 {
                assert!(
                    (after["analysis"]["arc_geometry"][i]["radius_mm"]
                        .as_f64()
                        .unwrap()
                        - 6.)
                        .abs()
                        < 1e-5
                );
            }
            let updated = c.ok("mass_properties", json!({"document_id":key}));
            assert!((updated["volume_mm3"].as_f64().unwrap() - volume(6.)).abs() < 0.1);
        }
        if name == "angular_bracket" {
            let sketch = &result["result"]["steps"][0];
            assert_eq!(sketch["constraint_status"], 51713);
            assert_eq!(sketch["initial_dof"], 0);
            let angle = &sketch["dimensions"][1];
            assert_eq!(angle["name"], "BracketDim_2");
            let volume = |height: f64| 6. * (40. * height - 32. * std::f64::consts::PI);
            assert!((properties["volume_mm3"].as_f64().unwrap() - volume(50.)).abs() < 0.1);
            let read =
                json!({"document_id":key,"sketch":"BracketSection","dimension_strategy":"angular"});
            let before = c.ok("inspect_freedom", read.clone());
            assert_eq!(before["analysis"]["degrees_of_freedom"], 0);
            assert_eq!(
                before["network"]["construction_lines"]
                    .as_array()
                    .unwrap()
                    .len(),
                1
            );
            c.ok("set_expressions",json!({"document_id":key,"edits":[{"name":angle["name"],"expected_expression":angle["expression"],"expression":"45 deg"}]}));
            let after = c.ok("inspect_freedom", read);
            assert_ne!(before["fingerprint"], after["fingerprint"]);
            let dim = after["analysis"]["dimensions"]
                .as_array()
                .unwrap()
                .iter()
                .find(|v| v["unit"] == "deg")
                .unwrap();
            assert!((dim["value"].as_f64().unwrap() - 45.).abs() < 1e-5);
            let updated = c.ok("mass_properties", json!({"document_id":key}));
            assert!((updated["volume_mm3"].as_f64().unwrap() - volume(40.)).abs() < 0.1);
        }
        if name == "constrained_plate" {
            let sketch = &result["result"]["steps"][0];
            assert_eq!(sketch["constraint_status"], 51713);
            assert_eq!(sketch["initial_dof"], 7);
            assert_eq!(sketch["dimensions"].as_array().unwrap().len(), 5);
            let dim = &sketch["dimensions"][0];
            assert_eq!(dim["name"], "PlateDim_1");
            let expected = |length: f64| 6. * (length * 30. - std::f64::consts::PI * 25.);
            assert!((properties["volume_mm3"].as_f64().unwrap() - expected(60.)).abs() < 0.1);
            c.ok("set_length",json!({"document_id":key,"name":dim["name"],"expected_expression":dim["expression"],"value_mm":70}));
            let updated = c.ok("mass_properties", json!({"document_id":key}));
            assert!((updated["volume_mm3"].as_f64().unwrap() - expected(70.)).abs() < 0.1);
        }
        if name == "sheet_transition" {
            assert_eq!(result["document"]["type"], "sheet_metal");
            assert_eq!(result["result"]["steps"][3]["feature"], "Reducer");
            let area = std::f64::consts::PI * 32.5 * f64::hypot(60., 15.);
            let v = properties["volume_mm3"].as_f64().unwrap();
            // A normal offset may put the neutral surface on either side.
            assert!((v / (area * 1.5) - 1.).abs() < 0.04, "{v}");
        }
        if name == "sheet_corner_blank" {
            assert_eq!(result["document"]["type"], "sheet_metal");
            scenario_sheet_finishes(&mut c, key);
            continue;
        }
        if name == "sheet_channel" {
            assert_eq!(result["document"]["type"], "sheet_metal");
            let info = c.ok("model_bends", json!({"document_id":key}));
            assert_eq!(info["total"], 2);
            c.ok("unfold", json!({"document_id":key}));
            let flat = c.ok("flat_bends", json!({"document_id":key}));
            assert!(flat["total_results"].as_u64().unwrap() >= 2);
            let row = &flat["rows"][0];
            let change = json!({"document_id":key,"index":row["index"],"id":row["id"],"expected_order":row["order"],"new_order":1,"allow_duplicate":true});
            assert_eq!(c.ok("bend_order", change)["result"]["order"], 1);
        }
        if name == "spring" {
            let args = json!({"document_id":key,"geometry_version":solids["geometry_version"],"input":{"feature":"CompressionSpring","definition":{"kind":"coil","pitch_mm":6,"turns":5}}});
            let changed = c.ok("revise_feature", args.clone());
            assert_eq!(changed["committed"], true);
            let new_volume = c.ok("mass_properties", json!({"document_id":key}))["volume_mm3"]
                .as_f64()
                .unwrap();
            assert!(
                (new_volume / properties["volume_mm3"].as_f64().unwrap() - 5. / 8.).abs() < 0.01
            );
            assert_eq!(c.call("revise_feature", args)["result"]["isError"], true);
        }
        if name == "linked_section" {
            let q = c.ok(
                "section_curves",
                json!({"document_id":key,"body":1,"point_mm":[0,0,10],"normal":[0,0,1]}),
            );
            assert_eq!(q["wires"], 2);
            let length = q["items"]
                .as_array()
                .unwrap()
                .iter()
                .map(|e| e["length_mm"].as_f64().unwrap())
                .sum::<f64>();
            assert!((length - 60. * std::f64::consts::PI).abs() < 1e-4, "{q}");
            let circles = c.ok(
                "sketch_info",
                json!({"document_id":key,"sketch":"MidSection","kind":"circle"}),
            );
            assert_eq!(circles["total"], 2);
        }
        if name == "gap_repair" {
            let gaps = c.ok(
                "sketch_gaps",
                json!({"document_id":key,"sketch":"Outline","max_gap_mm":0.1}),
            );
            assert_eq!(gaps["free_endpoints"], 0);
            assert!((properties["volume_mm3"].as_f64().unwrap() - 2400.).abs() < 20.);
        }
        if name == "arc_array" {
            let expected = 35000. - 5. * std::f64::consts::PI * 9. * 5.;
            assert!((properties["volume_mm3"].as_f64().unwrap() - expected).abs() < 0.1);
        }
        let stale=c.call("edit_feature",json!({"document_id":key,"geometry_version":"stale","input":{"feature":"Test","suppressed":true}}));
        assert_eq!(stale["result"]["isError"], true);
    }
}

#[test]
#[ignore = "Reads Autodesk's three Web sample parts with Apprentice 2023"]
fn saved_geometry() {
    let mut c = Client::new();
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    for (n, faces, edges) in [
        ("my_part1.ipt", 6, 12),
        ("bevel_gear-1.ipt", 105, 308),
        ("scissor_spring-1.ipt", 22, 60),
    ] {
        let path = std::path::Path::new(&root).join(n);
        let before = std::fs::read(&path).unwrap();
        let bodies = c.ok("file_geometry", json!({"path":path}));
        assert_eq!(bodies["total"], 1);
        assert_eq!(bodies["items"][0]["solid"], true, "{bodies}");
        assert_eq!(bodies["items"][0]["faces"], faces);
        assert_eq!(bodies["items"][0]["edges"], edges);
        assert!(bodies["items"][0]["bounds_mm"]["min"].is_array());
        for (selection, count) in [("faces", faces), ("edges", edges)] {
            let mut offset = 0;
            loop {
                let result = c.ok(
                    "file_geometry",
                    json!({"path":path,"body":1,"selection":selection,"offset":offset}),
                );
                assert_eq!(result["total"], count);
                assert_eq!(result["geometry_version"], bodies["geometry_version"]);
                for row in result["items"].as_array().unwrap() {
                    offset += 1;
                    assert_eq!(row["index"], offset);
                    assert!(row.get("error").is_none(), "{n} {row}");
                    assert_eq!(row["point_mm"].as_array().unwrap().len(), 3);
                    if n == "my_part1.ipt" && selection == "faces" {
                        assert_eq!(row["type"], "plane");
                        assert!((row["area_mm2"].as_f64().unwrap() - 2580.64).abs() < 0.001);
                    }
                }
                if result["next_offset"].is_null() {
                    break;
                }
                assert_eq!(result["next_offset"], offset);
            }
            assert_eq!(offset, count);
        }
        assert!(before == std::fs::read(&path).unwrap());
    }
}

#[test]
fn every_edit_has_an_offline_contract() {
    let mut client = Client::new();
    let dir = tempfile::tempdir().unwrap();
    let ide = dir.path().join("sample.ide");
    std::fs::write(&ide, b"validation only").unwrap();
    let step = dir.path().join("source.step");
    std::fs::write(&step, b"ISO-10303-21;\nEND-ISO-10303-21;").unwrap();
    let source = dir.path().join("source.ipt");
    std::fs::write(&source, b"validation only").unwrap();
    let sample = dir.path().join("unit.dxf");
    std::fs::write(
        &sample,
        "0\nSECTION\n2\nENTITIES\n0\nCIRCLE\n10\n0\n20\n0\n40\n10\n0\nENDSEC\n0\nEOF",
    )
    .unwrap();
    // Uses mock references, never submits the edits to Inventor.
    let inputs = json!({
        "rule_fillet":{"rule":{"name":"Outside","body":1,"groups":[{"radius_mm":2,"include":[{"side":"convex","curve":"line","parallel":[0,0,1],"adjacent":[{"surface":"plane"},{"surface":"plane"}]}]}],"exclude":[{"side":"either","anchor_box_mm":[[-1,-1,-1],[1,1,30]]}],"expected_edges":3},"fingerprint":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"},
        "plastic":{"name":"Post","shape":{"kind":"boss","panel":{"width_mm":56,"height_mm":42,"thickness_mm":2},"center_mm":[23,20],"outer_diameter_mm":12,"bore_mm":6,"rise_mm":14,"ribs":{"width_mm":2,"span_mm":26,"rise_mm":7}}},
        "constrained_path":{"name":"Frame1","network":{"points_mm":[[0,0,0],[20,0,0]],"lines":[[1,2]]},"auto_complete":true},
        "constrained_sketch":{"name":"Locked","plane":"XY","network":{"points_mm":[[0,0],[10,0]],"lines":[[1,2]]},"auto_complete":true},
        "modify_sketch":{"sketch":"Profile","edit":{"action":"move","entities":[{"kind":"line","index":1}],"delta_mm":[4,5]}},
        "spatial_curve":{"name":"Helix","curve":{"kind":"helix","axis_start_mm":[0,0,0],"axis_end_mm":[0,0,1],"start_mm":[5,0,0],"pitch_mm":3,"turns":5,"clockwise":true}},
        "spatial_constraint":{"path":"P","relation":"length","first":{"kind":"line","index":1},"expression":"60 mm"},
        "edit_fit_handles":{"sketch":"Rail","index":1,"spatial":true,"change":{"changes":[{"point":2,"tangent":[2,1,0]}],"max_deviation_mm":5},"fingerprint":"a".repeat(64)},
        "insert_fit_points":{"sketch":"Rail","index":1,"spatial":true,"insertion":{"stations":[{"after":2,"parameter_fraction":0.4}],"max_deviation_mm":2},"fingerprint":"a".repeat(64)},
        "split_fit_spline":{"sketch":"Rail","index":1,"spatial":true,"division":{"cuts":[3],"max_deviation_mm":2},"fingerprint":"a".repeat(64)},
        "insert_control_knots":{"sketch":"P","index":1,"spatial":true,"fingerprint":"a".repeat(64),"fractions":[0.28,0.85]},
        "edit_nurbs":{"sketch":"P","index":1,"fingerprint":"a".repeat(64),"change":{"source":{"spatial":{"order":2,"poles_mm":[[0,0,0],[1,0,1]],"knots":[0,0,1,1]}},"edits":[{"kind":"insert_knot","value":0.5}]}},
        "edit_spatial_spline":{"path":"P","spline":{"kind":"spline","index":1},"point":1,"tangent":[0,0,1]},
        "import_sketch":{"name":"Drawing","plane":"XY","file":{"format":"dxf","path":sample,"mm_per_unit":1}},
        "solid_sweep":{"name":"Keyway","tool":2,"path":"CutPath","operation":"cut","affected_bodies":[1],"keep_tool":true},
        "blend":{"name":"Blend","body":1,"shape":{"kind":"round","groups":[{"kind":"variable","edges":[1],"start_mm":1,"end_mm":2,"stations":[{"edge":1,"fraction":0.5,"radius_mm":3}]}]}},
        "pattern":{"name":"Array","bodies":[1],"operation":"new_body","layout":{"kind":"along_polyline","points_mm":[[0,0,0],[50,0,0],[50,20,0]],"stations_mm":[10,30,55],"sketch_name":"Stations"}},
        "derive":{"path":source,"style":"separate"},
        "thread_cut":{"name":"HelicalGroove","internal":false,"major_mm":10,"minor_mm":8,"pitch_mm":2,"turns":4,"start_z_mm":2,"clockwise":true,"mouth_mm":1.5,"root_mm":0.3,"relief":{"width_mm":2,"extra_depth_mm":0.5}},
        "surface":{"edit":{"action":"patch","name":"Fill","target":{"work_surface":1,"body":1},"edges":[1,2,3],"continuity":"g1"}},
        "direct_edit":{"edit":{"action":"translate","name":"Push","body":1,"faces":[3],"delta_mm":[0,0,5]}},
        "import_step":{"path":step},
        "insert_ifeature":{"name":"Emboss","path":ide,"bindings":[{"index":1,"kind":"plane","support":{"kind":"plane","name":"XY"}}]},
        "apply_styles":{"appearances":[{"asset":"Matte","bodies":[1]}]},
        "planar_solid":{"name":"Tetrahedron","vertices_mm":[[0,0,0],[20,0,0],[0,15,0],[0,0,20]],"faces":[[[1,3,2]],[[1,2,4]],[[2,3,4]],[[3,1,4]]]},
        "cage_solid":{"name":"Housing","shape":{"seed":{"kind":"box","size_mm":[70,44,26]},"edits":[{"action":"extrude","face":2,"delta_mm":[0,0,12],"inset_fraction":0.25},{"action":"subdivide","levels":2}]}},
        "bend_part":{"name":"Bend","body":1,"sketch":"Line","line":1,"shape":{"kind":"radius_angle","radius_mm":10,"angle_deg":30},"side":"positive"},
        "mark":{"name":"Logo","groups":[{"sketch":"Label","text_boxes":[1]}]},
        "decal":{"name":"Decal","sketch":"LogoImage","image":1,"body":1,"face":2},
        "client_feature":{"name":"Group","feature_type":"Pocket","elements":[{"kind":"feature","name":"Cut"}]},
        "core_cavity":{"name":"Mold","part_body":1,"workpiece_body":2,"runoff":[{"work_surface":1,"body":1}],"pull":[0,0,-1]},
        "sheet_feature":{"name":"Hem","feature":{"kind":"hem","body":1,"edges":[1],"style":{"kind":"single","gap_mm":0.5,"length_mm":10}}},
        "add_parameter":{"name":"WebWidth","expression":"3 mm","units":"mm"},
        "work_geometry":{"name":"PlaneHigh","kind":"offset_plane","plane":"XY","offset_mm":20},
        "sketch":{"name":"Drawing1","plane":"PlaneHigh","entities":[{"kind":"slot","start":[0,0],"end":[40,0],"width_mm":3}]},
        "path_3d":{"name":"P","curve":"spline","points_mm":[[0,0,0],[0,0,40],[10,0,50]]},
        "sketch_constraint":{"sketch":"Section","relation":"tangent","first":{"kind":"line","index":1},"second":{"kind":"arc","index":1}},
        "extrude":{"name":"X1","sketch":"S","operation":"new_body","direction":"negative","distance_mm":4,"opposite_mm":3,"taper_deg":2},
        "sector_revolve":{"name":"Hub","axis":"X","direction":"positive","angles_deg":[70,25],"operation":"new_body","section":{"kind":"polygons","name":"HubProfile","plane":"XY","loops_mm":[[[0,1],[2,1],[2,4],[0,4]]]}},
        "revolve":{"name":"R1","sketch":"S","axis":"Z","angle_deg":90,"direction":"positive","operation":"join"},
        "loft":{"name":"L1","sections":["S1","S2"],"operation":"surface"},
        "sweep":{"name":"Sweep1","sketch":"S","path":"P","operation":"join","twist_deg":30},
        "coil":{"name":"C1","sketch":"Wire","axis":"Z","operation":"join","pitch_mm":10,"turns":8,"clockwise":false},
        "hole":{"name":"H","plane":"XY","centers_mm":[[0,5]],"direction":"positive","tap":{"standard":"ISO Metric profile","designation":"M6x1","class":"6H"}},
        "thread":{"name":"Thread1","body":1,"face":2,"local_edge":1,"internal":false,"spec":{"standard":"ISO Metric profile","designation":"M6x1","class":"6g"}},
        "rib":{"name":"Rib1","sketch":"R","thickness_mm":2,"web":false,"reverse":true},
        "emboss":{"name":"Stamp","sketch":"S","engrave":true,"depth_mm":0.2,"direction":"negative"},
        "rectangular_pattern":{"name":"Grid","features":["H"],"first":{"axis":"X","count":3,"spacing_mm":8}},
        "circular_pattern":{"name":"Polar","features":["H"],"axis":"Z","angle_deg":360,"count":6},
        "mirror":{"name":"Mirror","features":["H"],"plane":"XZ"},
        "shell":{"name":"Shell","body":1,"open_faces":[2],"thickness_mm":1,"side":"inside"},
        "draft":{"name":"Draft","body":1,"faces":[2,4],"plane":"XY","angle_deg":3},
        "thicken":{"name":"Wall","body":1,"faces":[1],"distance_mm":2,"direction":"positive","operation":"join"},
        "boundary_patch":{"name":"Fill","sketch":"S"},
        "split_body":{"name":"Split","body":2,"plane":"XY"},
        "combine":{"name":"Join","base":1,"tools":[2],"operation":"join","keep_tools":false},
        "move_bodies":{"name":"Move","bodies":[2],"translation_mm":[10,0,0],"rotation":{"axis":"Z","angle_deg":20}},
        "finish_edges":{"name":"Fillet","body":1,"edges":[3,4],"kind":"fillet","size_mm":1},
        "revise_feature":{"feature":"Spring","definition":{"kind":"coil","pitch_mm":4,"turns":6}},
        "edit_feature":{"feature":"Seed","new_name":"Original","suppressed":false},
        "set_material":{"asset":"TestMaterial"}
    });
    let result = client.request("tools/list", json!({}));
    let tools = result["result"]["tools"].as_array().unwrap();
    let mut count = 0;
    for t in tools {
        // This standalone file exporter uses input for a mesh or STEP.
        // It cannot run as a validate_model step.
        if t["name"] == "inventor_mesh_heal" {
            assert_eq!(t["annotations"]["readOnlyHint"], false);
            assert_eq!(t["annotations"]["destructiveHint"], false);
            assert!(t["inputSchema"]["properties"]["solidify"].is_object());
            let options = &t["inputSchema"]["$defs"]["Solidify"]["properties"];
            assert!(options["confirm_copy"].is_object());
            continue;
        }
        // A read-only analysis may also name its geometry source "input".
        // Only model edits participate in the validate_model step union.
        if t["inputSchema"]["properties"].get("input").is_none()
            || t["annotations"]["readOnlyHint"] == true
        {
            continue;
        }
        let op = t["name"]
            .as_str()
            .unwrap()
            .strip_prefix("inventor_")
            .unwrap();
        let input = inputs
            .get(op)
            .unwrap_or_else(|| panic!("Missing case for {op}"));
        let v = client.ok(
            "validate_model",
            json!({"document_id":"existing","steps":[{"op":op,"input":input}]}),
        );
        assert_eq!(v["valid"], true, "{op}");
        count += 1;
    }
    assert_eq!(count, 61);
}

#[test]
#[ignore = "Requires Inventor 2023 Web samples and Apprentice"]
fn topology_across_processes() {
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    let dir = tempfile::tempdir().unwrap();
    let make_client = || Client::with_keys(Some(dir.path()));
    let mut c = make_client();
    let source = json!({"path":std::path::Path::new(&root).join("my_part1.ipt")});
    let faces=c.ok("select_geometry",json!({"source":source,"body":1,"selection":"faces","geometry":"plane","normal":[0,0,1],"sort":"max_z"}));
    assert_eq!(faces["total"], 1, "{faces}");
    let index = &faces["items"][0]["index"];
    assert!((faces["items"][0]["bounds_center_mm"][2].as_f64().unwrap() - 25.4).abs() < 1e-5);
    let near = c.ok(
        "select_geometry",
        json!({"source":source,"body":1,"selection":"faces","near_mm":[0,0,30],"within_mm":5}),
    );
    assert_eq!(near["total"], 1);
    assert_eq!(near["items"][0]["index"], *index);
    assert!((near["items"][0]["distance_mm"].as_f64().unwrap() - 4.6).abs() < 1e-5);
    let adj = c.ok(
        "adjacency",
        json!({"source":source,"body":1,"selection":"faces","index":index,"mirror_plane":"XY"}),
    );
    assert_eq!(adj["loops"][0]["outer"], true);
    assert_eq!(adj["loops"][0]["edges"].as_array().unwrap().len(), 4);
    assert_eq!(
        adj["mirror_candidates_by_bounds"].as_array().unwrap().len(),
        1
    );
    let edge = &adj["loops"][0]["edges"][0];
    let v = c.ok(
        "remember_geometry",
        json!({"source":source,"body":1,"selection":"faces","indices":[index]}),
    );
    let w = c.ok(
        "remember_geometry",
        json!({"source":source,"body":1,"selection":"edges","indices":[edge]}),
    );
    let refs = json!([v["items"][0]["reference"], w["items"][0]["reference"]]);
    drop(c);
    let mut c = make_client();
    let found = c.ok(
        "resolve_geometry",
        json!({"source":source,"references":refs}),
    );
    assert_eq!(&found["items"][0]["index"], index);
    assert_eq!(&found["items"][1]["index"], edge);
    let other = json!({"path":std::path::Path::new(&root).join("bevel_gear-1.ipt")});
    let r = c.call(
        "resolve_geometry",
        json!({"source":other,"references":refs}),
    );
    assert_eq!(r["result"]["isError"], true);
    let wrong = c.call(
        "resolve_geometry",
        json!({"source":source,"references":["../bad"]}),
    );
    assert_eq!(wrong["result"]["isError"], true);
    let stale=c.call("select_geometry",json!({"source":{"path":source["path"],"geometry_version":"wrong"},"body":1,"selection":"edges"}));
    assert_eq!(stale["result"]["isError"], true);
    let g = c.ok("hole_groups", json!({"source":other,"body":1}));
    assert!(g["groups"].is_array());
    let circles=c.ok("select_geometry",json!({"source":other,"body":1,"selection":"edges","geometry":"circle","radius_mm":20.502,"tolerance_mm":0.01}));
    assert!(circles["total"].as_i64().unwrap() > 0);
    std::fs::write(dir.path().join(refs[0].as_str().unwrap()), b"{}").unwrap();
    let tampered = c.call(
        "resolve_geometry",
        json!({"source":source,"references":refs}),
    );
    assert_eq!(tampered["result"]["isError"], true);
}

#[test]
fn advanced_extents() {
    let mut c = Client::new();
    let edit = json!({"name":"Body","sketch":"Outline","operation":"join","direction":"positive","affected_bodies":[1],"contours":[1,3]});
    for op in ["extrude", "revolve"] {
        for limit in [
            json!({"kind":"next","body":1}),
            json!({"kind":"to","end":{"kind":"face","body":1,"index":3}}),
            json!({"kind":"between","start":{"kind":"plane","name":"XY"},"end":{"kind":"plane","name":"Top"}}),
            json!({"kind":"from_face","start":{"kind":"face","body":2,"index":1},"distance_mm":8,"opposite_mm":2}),
        ] {
            let mut input = edit.clone();
            if op == "revolve" {
                input["axis"] = json!("Z");
            }
            input["limit"] = limit.clone();
            let plan = |i: &Value| json!({"document_id":"existing","steps":[{"op":op,"input":i}]});
            if op == "revolve" && limit["kind"] == "from_face" {
                assert_eq!(
                    c.call("validate_model", plan(&input))["result"]["isError"],
                    true
                );
                continue;
            }
            assert_eq!(c.ok("validate_model", plan(&input))["valid"], true);
            let mut invalid = input.clone();
            invalid["contours"] = json!([1, 1]);
            assert_eq!(
                c.call("validate_model", plan(&invalid))["result"]["isError"],
                true
            );
            input[if op == "revolve" {
                "angle_deg"
            } else {
                "distance_mm"
            }] = json!(20);
            assert_eq!(
                c.call("validate_model", plan(&input))["result"]["isError"],
                true
            );
        }
    }
}
#[test]
fn catalog_matches_transport() {
    let output = Command::new(env!("CARGO_BIN_EXE_inventor2023-mcp"))
        .arg("--tools-json")
        .output()
        .unwrap();
    assert!(output.status.success());
    let catalog: Vec<Value> = serde_json::from_slice(&output.stdout).unwrap();
    let mut c = Client::new();
    let mut live = c.request("tools/list", json!({}))["result"]["tools"]
        .as_array()
        .unwrap()
        .clone();
    live.sort_by(|a, b| a["name"].as_str().cmp(&b["name"].as_str()));
    assert!(live == catalog, "Exported schemas must match tools/list");
}
#[test]
#[ignore = "Requires a licensed and idle Inventor 2023. Creates a new part."]
fn live_history() {
    clean_session();
    scenario_history();
}
fn scenario_history() {
    let mut c = Client::new();
    let r=c.ok("build_model",json!({"steps":[
        {"op":"sketch","input":{"plane":"XY","name":"Square","entities":[{"kind":"rectangle","a":[0,0],"b":[10,10]}]}},
        {"op":"extrude","input":{"name":"Base","sketch":"Square","direction":"positive","operation":"new_body","distance_mm":10,"contours":[1]}}
    ]}));
    let key = &r["document"]["document_id"];
    let impact = c.ok(
        "part_impact",
        json!({"document_id":key,"group":"features","name":"Base"}),
    );
    assert!(
        impact["items"]
            .as_array()
            .unwrap()
            .iter()
            .any(|n| n["name"] == "Square" && n["upstream"].is_array()),
        "{impact}"
    );
    let contours = c.ok(
        "profile_contours",
        json!({"document_id":key,"sketch":"Square"}),
    );
    assert_eq!(contours["contours"][0]["text"], false);
    assert_eq!(contours["contours"][0]["closed"], true);
    let mass = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":key}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    assert!((mass(&mut c) - 1000.).abs() < 0.01);
    let original = c.ok(
        "select_geometry",
        json!({"source":{"document_id":key},"body":1,"selection":"faces","normal":[0,0,1]}),
    );
    assert_eq!(original["total"], 1);
    let remembered=c.ok("remember_geometry",json!({"source":{"document_id":key},"body":1,"selection":"faces","indices":[original["items"][0]["index"]]}));
    let mut change = json!({"document_id":key,"geometry_version":r["result"]["geometry_version"],"edit":{"action":"extrusion","feature":"Base","direction":"positive","distance_mm":20}});
    c.ok("feature_history", change.clone());
    assert!((mass(&mut c) - 2000.).abs() < 0.01);
    change["edit"]["distance_mm"] = json!(30);
    assert_eq!(c.call("feature_history", change)["result"]["isError"], true);
    let audit = c.ok(
        "feature_audit",
        json!({"document_id":key,"group":"features"}),
    );
    assert_eq!(audit["items"][0]["health"], "up_to_date");
    let states = c.ok("model_states", json!({"document_id":key}));
    assert!(states["active"].is_string());
    assert!((mass(&mut c) - 2000.).abs() < 0.01);
    let probe = c.ok(
        "fillet_probe",
        json!({"document_id":key,"geometry_version":states["geometry_version"],
        "body":1,"edges":[1],"radius_mm":1.,"minimum_mm":0.1,"resolution_mm":0.01}),
    );
    assert_eq!(probe["committed"], false);
    assert_eq!(probe["requested_succeeded"], true, "{probe}");
    let blend = json!({"body":1,"name":"TrialVariable","chain":false,
        "shape":{"kind":"round","groups":[{"kind":"variable","edges":[1],"start_mm":1.,"end_mm":2.,
            "stations":[{"edge":1,"fraction":0.5,"radius_mm":1.5}]}]}});
    let trial = json!({"document_id":key,"geometry_version":states["geometry_version"],"blend":blend,
        "scales":[0.5],"isolate":true});
    let mut stale = trial.clone();
    stale["geometry_version"] = json!("old");
    assert_eq!(c.call("blend_probe", stale)["result"]["isError"], true);
    let advanced = c.ok("blend_probe", trial);
    assert_eq!(advanced["committed"], false);
    assert_eq!(advanced["requested_succeeded"], true, "{advanced}");
    assert_eq!(advanced["trials"].as_array().unwrap().len(), 2);
    assert_eq!(advanced["trials"][1]["success"], true);
    assert!((mass(&mut c) - 2000.).abs() < 0.01);
    let mut search = json!({"source":{"document_id":key},"reference":remembered["items"][0]["reference"],"body":1,"max_distance_mm":10.1});
    let candidates = c.ok("reference_candidates", search.clone());
    assert_eq!(candidates["total"], 1);
    let candidate = &candidates["items"][0];
    assert!(
        (candidate["comparison"]["center_distance_mm"]
            .as_f64()
            .unwrap()
            - 10.)
            .abs()
            < 0.001
    );
    search["source"]["geometry_version"] = candidates["geometry_version"].clone();
    let bound = c.ok(
        "rebind_geometry",
        json!({"search":search,"index":candidate["index"],"fingerprint":candidate["fingerprint"]}),
    );
    let seed=c.ok("sketch",json!({"document_id":key,"input":{"name":"SupportCheck","plane":"XY","entities":[{"kind":"circle","center":[2,2],"diameter_mm":1}]}}));
    c.ok("feature_history",json!({"document_id":key,"geometry_version":seed["result"]["geometry_version"],"edit":{"action":"reattach_reference","sketch":"SupportCheck","reference":bound["reference"]}}));
    let states = c.ok("model_states", json!({"document_id":key}));
    let other = c.ok(
        "plate",
        json!({"length_mm":15,"width_mm":10,"thickness_mm":10}),
    );
    let comparison = c.ok(
        "volume_difference",
        json!({"native":true,
        "before":{"document_id":key,"geometry_version":states["geometry_version"]},
        "after":{"document_id":other["document"]["document_id"]},"before_body":1,"after_body":1}),
    );
    for (k, v) in [
        ("common_mm3", 1000.),
        ("removed_mm3", 1000.),
        ("added_mm3", 500.),
    ] {
        assert!(
            (comparison[k].as_f64().unwrap() - v).abs() < 0.01,
            "{comparison}"
        );
    }
}

#[test]
fn sketch_validation() {
    let mut c = Client::new();
    rejected(
        &mut c,
        json!([{"op":"sketch","input":{"name":"Cuts","plane":"XY","entities":[{"kind":"project_cut","name":"A"},{"kind":"project_cut","name":"B"}]}}]),
        "only one projected cut",
    );
    let sketch = json!({"op":"sketch","input":{"name":"A","plane":"XY","entities":[{"kind":"circle","center":[1,2],"diameter_mm":2}]}});
    rejected(
        &mut c,
        json!([sketch,{"op":"modify_sketch","input":{"sketch":"A","edit":{"action":"close_gaps","max_gap_mm":0.1,"expected_pairs":0}}}]),
        "unambiguous pairs",
    );
    rejected(
        &mut c,
        json!([sketch,{"op":"modify_sketch","input":{"sketch":"A","edit":{"action":"polar","center":[0,0],"entities":[{"kind":"circle","index":1}],"count":5,"step_deg":90}}}]),
        "Overlapping",
    );
    rejected(
        &mut c,
        json!([{"op":"work_geometry","input":{"kind":"derived","name":"Middle","method":"mid_plane","refs":[{"kind":"plane","name":"XY"},{"kind":"plane","name":"xy"}]}}]),
        "Repeated support",
    );
    rejected(
        &mut c,
        json!([{"op":"work_geometry","input":{"kind":"derived","name":"Ax","method":"two_point_axis","refs":[{"kind":"point","name":"Missing"},{"kind":"point","name":"Other"}]}}]),
        "Unknown point",
    );
    rejected(
        &mut c,
        json!([{"op":"spatial_curve","input":{"name":"Curve","curve":{"kind":"helix","axis_start_mm":[0,0,0],"axis_end_mm":[0,0,1],"start_mm":[1,0,1],"turns":5,"pitch_mm":5,"clockwise":true}}}]),
        "Helix start",
    );
    rejected(
        &mut c,
        json!([{"op":"path_3d","input":{"name":"P","curve":"polyline","points_mm":[[0,0,0],[0,1,0]]}},{"op":"spatial_constraint","input":{"path":"P","relation":"length","first":{"kind":"circle","index":1}}}]),
        "Incorrect spatial entity",
    );
    rejected(
        &mut c,
        json!([{"op":"sketch","input":{"name":"S","plane":"XY","entities":[{"kind":"equation","x":"t","y":"bad();","min":0,"max":1}]}}]),
        "Invalid numeric",
    );
}
#[test]
#[ignore = "Requires licensed idle Inventor 2023. Creates a new spatial sketch."]
fn live_spatial() {
    clean_session();
    scenario_spatial();
}
fn scenario_spatial_repair(c: &mut Client) {
    let build: Value =
        serde_json::from_str(include_str!("../examples/spatial_repair.json")).unwrap();
    let built = c.ok("build_model", build);
    let doc = &built["document"]["document_id"];
    let size = &built["result"]["steps"][1]["dimensions"][0];
    assert_eq!(size["name"], "RodSize_1");
    let check_volume = |c: &mut Client, length: f64| {
        let mass = c.ok("mass_properties", json!({"document_id":doc}));
        assert!(
            (mass["volume_mm3"].as_f64().unwrap() - 16. * std::f64::consts::PI * length).abs()
                < 0.1,
            "{mass}"
        );
    };
    check_volume(c, 30.);
    let request = json!({"document_id":doc,"path":"RodPath","max_gap_mm":0.05});
    let probe = c.ok("spatial_repair_plan", request.clone());
    assert_eq!(probe["can_apply"], false);
    assert_eq!(probe["proposed"]["original_gap_count"], 1);
    let before = &probe["original"]["network"];
    let find = |z: f64| {
        before["points_mm"]
            .as_array()
            .unwrap()
            .iter()
            .position(|p| (p[2].as_f64().unwrap() - z).abs() < 1e-5)
            .unwrap()
            + 1
    };
    let keep = find(30.);
    let drop = find(30.02);
    let mut request = request;
    request["merge_points"] = json!([[keep, drop]]);
    request["constrain_tangencies"] = json!(true);
    let preview = c.ok("spatial_repair_plan", request);
    assert_eq!(preview["can_apply"], true, "{preview}");
    assert_eq!(preview["proposed"]["degrees_of_freedom"], 1);
    assert_eq!(preview["dimensions"][0]["name"], size["name"]);
    assert!(preview["feature_count"].as_u64().unwrap() >= 1);
    assert!(!preview["dependents"].as_array().unwrap().is_empty());
    let mut edit = json!({"repair":preview["request"],"fingerprint":preview["fingerprint"]});
    let mut wrong = edit.clone();
    wrong["repair"]["constrain_tangencies"] = json!(false);
    assert_eq!(
        c.call("repair_spatial_path", wrong)["result"]["isError"],
        true
    );
    let trial = c.ok("repair_spatial_path", edit.clone());
    assert_eq!(trial["committed"], false);
    assert_eq!(trial["fits"], true, "{trial}");
    assert_eq!(trial["rollback_verified"], true);
    assert_eq!(
        c.ok("spatial_repair_plan", preview["request"].clone())["fingerprint"],
        preview["fingerprint"]
    );
    check_volume(c, 30.);
    edit["commit"] = json!(true);
    let applied = c.ok("repair_spatial_path", edit.clone());
    assert_eq!(applied["committed"], true);
    let result = &applied["result"];
    assert_eq!(result["point_map"][keep - 1], result["point_map"][drop - 1]);
    assert_eq!(result["network"]["points_mm"].as_array().unwrap().len(), 3);
    assert_eq!(result["dimensions_preserved"], 1);
    assert_eq!(result["constraints_preserved"], 2);
    assert_eq!(
        result["dependents_preserved"],
        preview["dependents"].as_array().unwrap().len()
    );
    assert_eq!(result["degrees_of_freedom"], 1);
    assert_eq!(
        c.call("repair_spatial_path", edit)["result"]["isError"],
        true
    );
    check_volume(c, 30.);
    c.ok("set_length",json!({"document_id":doc,"name":size["name"],"expected_expression":size["expression"],"value_mm":35}));
    check_volume(c, 35.);
    let post = c.ok(
        "inspect_spatial_freedom",
        json!({"document_id":doc,"path":"RodPath"}),
    );
    let joints = c.ok("spatial_joints", json!({"network":post["network"]}));
    assert_eq!(joints["joints"][0]["continuity"], "g2");
    assert!((joints["joints"][0]["point_mm"][2].as_f64().unwrap() - 35.).abs() < 1e-5);
}
fn scenario_spatial() {
    let mut c = Client::new();
    scenario_handle_freedom(&mut c);
    scenario_fit_handles(&mut c);
    scenario_fit_stations(&mut c);
    scenario_fit_split(&mut c);
    scenario_control_knots(&mut c);
    scenario_spline_links(&mut c);
    scenario_nurbs_edits(&mut c);
    scenario_control_loops(&mut c);
    scenario_fit_splines(&mut c);
    scenario_spatial_repair(&mut c);
    let plan: Value =
        serde_json::from_str(include_str!("../examples/spatial_joints.json")).unwrap();
    let built = c.ok("build_model", plan);
    let doc = &built["document"]["document_id"];
    let steps = &built["result"]["steps"];
    assert_eq!(
        steps[0]["ellipse_connections"],
        json!([{"point":2,"ellipses":[2,1],"linked_anchor":true}])
    );
    assert_eq!(steps[1]["ellipse_connections"].as_array().unwrap().len(), 2);
    for (name, points, dof, closed) in [
        ("CrossPlaneBend", 3, 5, false),
        ("ClosedOval", 2, 14, true),
        ("SmoothRoute", 6, 18, false),
    ] {
        let inspected = c.ok(
            "inspect_spatial_freedom",
            json!({"document_id":doc,"path":name}),
        );
        assert_eq!(
            inspected["network"]["points_mm"].as_array().unwrap().len(),
            points,
            "{inspected}"
        );
        assert_eq!(
            inspected["analysis"]["degrees_of_freedom"], dof,
            "{inspected}"
        );
        let connectivity = c.ok("spatial_joints", json!({"network":inspected["network"]}));
        assert_eq!(connectivity["components"].as_array().unwrap().len(), 1);
        assert_eq!(connectivity["components"][0]["closed"], closed);
        assert_eq!(connectivity["suggestions"], json!([]));
        if name == "CrossPlaneBend" {
            assert_eq!(
                inspected["network"]["constraints"][0]["kind"],
                "tangent_ellipses"
            );
            let joint = &connectivity["joints"][0];
            assert_eq!(joint["continuity"], "g1");
            assert_eq!(
                joint["point"],
                inspected["analysis"]["ellipse_contacts"][0]["shared_point"]
            );
        }
    }
    let arcs: Value =
        serde_json::from_str(include_str!("../examples/spatial_elliptical_arcs.json")).unwrap();
    let result = c.ok("build_model", arcs);
    let doc = &result["document"]["document_id"];
    let source = &result["result"]["steps"][0]["ellipse_sources"][0]["dimensions"][0];
    assert_eq!(source["name"], "Bend_E1_Major");
    let linked = json!({"document_id":doc,"path":"InclinedQuarter"});
    let detached = json!({"document_id":doc,"path":"QuarterTail"});
    let before = c.ok("inspect_spatial_freedom", linked.clone());
    let free = c.ok("inspect_spatial_freedom", detached.clone());
    assert_eq!(before["analysis"]["intrinsic_rank"], 14, "{before}");
    assert_eq!(free["analysis"]["degrees_of_freedom"], 0, "{free}");
    let info = c.ok(
        "spatial_entities",
        json!({"document_id":doc,"path":"InclinedQuarter","kind":"elliptical_arc"}),
    );
    assert_eq!(info["total"], 1);
    let len = before["analysis"]["ellipse_arcs"][0]["length_mm"]
        .as_f64()
        .unwrap();
    assert!((info["items"][0]["length_mm"].as_f64().unwrap() - len).abs() < 1e-5);
    c.ok("set_length",json!({"document_id":doc,"name":source["name"],"expected_expression":source["expression"],"value_mm":20}));
    let after = c.ok("inspect_spatial_freedom", linked);
    let stable = c.ok("inspect_spatial_freedom", detached);
    assert_ne!(after["fingerprint"], before["fingerprint"]);
    assert!(
        (after["analysis"]["ellipse_arcs"][0]["chord_mm"]
            .as_f64()
            .unwrap()
            - 20f64.hypot(8.))
        .abs()
            < 1e-5
    );
    assert!(
        (stable["analysis"]["ellipse_arcs"][0]["length_mm"]
            .as_f64()
            .unwrap()
            - len)
            .abs()
            < 1e-5
    );
    assert_eq!(stable["analysis"]["degrees_of_freedom"], 0);
    let ellipses: Value =
        serde_json::from_str(include_str!("../examples/spatial_ellipses.json")).unwrap();
    let built = c.ok("build_model", ellipses);
    let key = &built["document"]["document_id"];
    let steps = &built["result"]["steps"];
    assert_eq!(steps[0]["fully_constrained"], true);
    let major = &steps[0]["ellipse_sources"][0]["dimensions"][0];
    assert_eq!(major["name"], "Orbit_E1_Major");
    let linked = json!({"document_id":key,"path":"InclinedOval"});
    let free = json!({"document_id":key,"path":"DetachedOval"});
    let a = c.ok("inspect_spatial_freedom", linked.clone());
    let b = c.ok("inspect_spatial_freedom", free.clone());
    assert_eq!(a["analysis"]["intrinsic_rank"], 8, "{a}");
    assert_eq!(b["analysis"]["degrees_of_freedom"], 1, "{b}");
    assert_eq!(b["network"]["ellipses"][0]["linked"], false);
    c.ok("set_length",json!({"document_id":key,"name":major["name"],"expected_expression":major["expression"],"value_mm":18}));
    let after = c.ok("inspect_spatial_freedom", linked);
    assert_ne!(after["fingerprint"], a["fingerprint"]);
    assert!(
        (after["network"]["ellipses"][0]["major_radius_mm"]
            .as_f64()
            .unwrap()
            - 18.)
            .abs()
            < 1e-5
    );
    let stable = c.ok("inspect_spatial_freedom", free);
    assert!(
        (stable["network"]["ellipses"][0]["major_radius_mm"]
            .as_f64()
            .unwrap()
            - 15.)
            .abs()
            < 1e-5
    );
    assert_eq!(stable["analysis"]["degrees_of_freedom"], 1);
    let mut frame: Value =
        serde_json::from_str(include_str!("../examples/spatial_frame.json")).unwrap();
    let created = c.ok("build_model", frame.clone());
    let row = &created["result"]["steps"][0];
    assert_eq!(row["fully_constrained"], true, "{row}");
    assert_eq!(row["initial_dof"], 7);
    assert_eq!(row["dimensions"].as_array().unwrap().len(), 3);
    let first = &row["dimensions"][0];
    assert_eq!(first["name"], "RouteSize_1");
    let key = &created["document"]["document_id"];
    c.ok("set_length",json!({"document_id":key,"name":first["name"],"expected_expression":first["expression"],"value_mm":45}));
    let coords = c.ok(
        "spatial_entities",
        json!({"document_id":key,"path":"RouteFrame","kind":"point"}),
    );
    assert_eq!(coords["total"], 4);
    assert!(
        (coords["items"][3]["point_mm"][0].as_f64().unwrap() - 45.).abs() < 1e-5,
        "{coords}"
    );
    frame["steps"][0]["input"]["auto_complete"] = json!(false);
    let open = c.ok("build_model", frame);
    let q = json!({"document_id":open["document"]["document_id"],"path":"RouteFrame"});
    let review = c.ok("inspect_spatial_freedom", q.clone());
    assert_eq!(review["analysis"]["degrees_of_freedom"], 7, "{review}");
    assert_eq!(review["can_complete"], true);
    let mut patch = q.clone();
    patch["fingerprint"] = json!("old");
    assert_eq!(
        c.call("complete_spatial_freedom", patch.clone())["result"]["isError"],
        true
    );
    let fresh = c.ok("inspect_spatial_freedom", q.clone());
    patch["fingerprint"] = fresh["fingerprint"].clone();
    let after = c.ok("complete_spatial_freedom", patch);
    assert_eq!(after["result"]["fully_constrained"], true);
    let check = c.ok("inspect_spatial_freedom", q);
    assert_eq!(check["analysis"]["degrees_of_freedom"], 0, "{check}");
    assert_eq!(check["can_complete"], false);
    let curved: Value =
        serde_json::from_str(include_str!("../examples/spatial_curves.json")).unwrap();
    let made = c.ok("build_model", curved);
    let id = &made["document"]["document_id"];
    let arc = c.ok(
        "inspect_spatial_freedom",
        json!({"document_id":id,"path":"ElbowGuide"}),
    );
    assert_eq!(arc["analysis"]["degrees_of_freedom"], 0, "{arc}");
    assert_eq!(arc["curve_status"][0], 51713);
    let radius = &made["result"]["steps"][1]["dimensions"][0];
    assert_eq!(radius["name"], "RingSize_1");
    c.ok("set_length",json!({"document_id":id,"name":"RingSize_1","expected_expression":radius["expression"],"value_mm":12}));
    let ring = c.ok(
        "inspect_spatial_freedom",
        json!({"document_id":id,"path":"RingGuide"}),
    );
    assert_eq!(ring["analysis"]["degrees_of_freedom"], 3, "{ring}");
    assert!((ring["network"]["curves"][0]["radius_mm"].as_f64().unwrap() - 12.).abs() < 1e-5);
    let info = c.ok(
        "spatial_entities",
        json!({"document_id":id,"path":"RingGuide","kind":"circle"}),
    );
    assert!(info["items"][0]["center_mm"].is_array());
    let example: Value =
        serde_json::from_str(include_str!("../examples/spatial_spline.json")).unwrap();
    let spline = c.ok("build_model", example);
    let doc = &spline["document"]["document_id"];
    let req = json!({"document_id":doc,"path":"ControlGuide"});
    let plan = c.ok("inspect_spatial_freedom", req.clone());
    assert_eq!(plan["analysis"]["degrees_of_freedom"], 6, "{plan}");
    assert_eq!(
        plan["network"]["control_splines"][0]
            .as_array()
            .unwrap()
            .len(),
        4
    );
    assert_eq!(plan["network"]["lines"].as_array().unwrap().len(), 1);
    assert_eq!(
        plan["analysis"]["spline_mobile"][0]["start_direction_mobile"],
        false
    );
    let mm = plan["spline_lengths_mm"][0].as_f64().unwrap();
    assert!(mm > 35. && mm < 40.00001);
    let read = c.ok(
        "spatial_entities",
        json!({"document_id":doc,"path":"ControlGuide","kind":"control_spline"}),
    );
    assert!((read["items"][0]["length_mm"].as_f64().unwrap() - mm).abs() < 1e-6);
    assert_eq!(plan["can_complete"], true, "{plan}");
    let mut finish = req.clone();
    finish["fingerprint"] = plan["fingerprint"].clone();
    c.ok("complete_spatial_freedom", finish);
    let done = c.ok("inspect_spatial_freedom", req);
    assert_eq!(done["analysis"]["degrees_of_freedom"], 0, "{done}");
    assert_eq!(done["spline_status"][0], 51713);
    let mut part: Value =
        serde_json::from_str(include_str!("../examples/constrained_plate.json")).unwrap();
    part["steps"].as_array_mut().unwrap().truncate(1);
    part["steps"][0]["input"]["auto_complete"] = json!(false);
    let seeded = c.ok("build_model", part);
    let key = &seeded["document"]["document_id"];
    let req = json!({"document_id":key,"sketch":"PlateSection"});
    let plan = c.ok("inspect_freedom", req.clone());
    assert_eq!(plan["can_complete"], true, "{plan}");
    assert_eq!(plan["analysis"]["degrees_of_freedom"], 7);
    let mut finish = req.clone();
    finish["fingerprint"] = json!("stale");
    assert_eq!(
        c.call("complete_freedom", finish.clone())["result"]["isError"],
        true
    );
    let reviewed = c.ok("inspect_freedom", req.clone());
    finish["fingerprint"] = reviewed["fingerprint"].clone();
    let edited = c.ok("complete_freedom", finish);
    assert_eq!(edited["result"]["constraint_status"], 51713);
    let done = c.ok("inspect_freedom", req);
    assert_eq!(done["analysis"]["degrees_of_freedom"], 0, "{done}");
    assert_eq!(done["can_complete"], false);

    let plan: Value =
        serde_json::from_str(include_str!("../examples/reference_frame.json")).unwrap();
    let frame = c.ok("build_model", plan);
    for i in 3..=8 {
        let step = &frame["result"]["steps"][i];
        assert_eq!(step["health"], 11778, "{step}");
        assert_eq!(step["redefined"], i == 4 || i == 8, "{step}");
    }
    let tilt: Value = serde_json::from_str(include_str!("../examples/axis_plane.json")).unwrap();
    let tilted = c.ok("build_model", tilt);
    for i in [3usize, 6] {
        let axis = &tilted["result"]["steps"][i];
        assert_eq!(axis["references_verified"], true);
        assert_eq!(axis["construction_axis"], i == 6);
        assert!(axis["solved"]["max_residual_mm"].as_f64().unwrap() < 1e-6);
    }
    let key = &tilted["document"]["document_id"];
    let planes = c.ok("part_tree", json!({"document_id":key,"group":"planes"}));
    let plane = planes["items"]
        .as_array()
        .unwrap()
        .iter()
        .find(|v| v["name"] == "TiltPlane")
        .unwrap();
    assert!((plane["normal"][2].as_f64().unwrap().abs() - 12. / 13.).abs() < 1e-8);
    let properties = c.ok("mass_properties", json!({"document_id":key}));
    assert!((properties["volume_mm3"].as_f64().unwrap() - 288. * std::f64::consts::PI).abs() < 0.1);
    let faces = c.ok(
        "geometry",
        json!({"document_id":key,"body":1,"selection":"faces"}),
    );
    let mut caps = 0;
    for face in faces["items"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|row| row["type"] == "plane")
    {
        let n = &face["normal"];
        let projection = (-5. * n[1].as_f64().unwrap() + 12. * n[2].as_f64().unwrap()) / 13.;
        assert!((projection.abs() - 1.).abs() < 1e-8);
        caps += 1;
    }
    assert_eq!(caps, 2);
    let plan: Value = serde_json::from_str(include_str!("../examples/helix_path.json")).unwrap();
    let r = c.ok("build_model", plan);
    assert!(r["result"]["steps"][0]["added"].as_u64().unwrap() > 0);
    let info = c.ok(
        "spatial_entities",
        json!({"document_id":r["document"]["document_id"],"path":"PitchCurve","kind":"point"}),
    );
    assert_eq!(info["health"], 11778);
    let loops: Value =
        serde_json::from_str(include_str!("../examples/periodic_paths.json")).unwrap();
    let made = c.ok("build_model", loops);
    for audit in [
        &made["result"]["steps"][0]["nurbs"][0],
        &made["result"]["steps"][1]["nurbs"],
    ] {
        assert_eq!(audit["periodic_input"], true);
        assert!(audit["seam_gap_mm"].as_f64().unwrap() < 1e-5);
    }
    let info=c.ok("spatial_entities",json!({"document_id":made["document"]["document_id"],"path":"CamTrack","kind":"fixed_spline"}));
    assert_eq!(info["total"], 1);
    assert_eq!(info["health"], 11778);
    let plan: Value =
        serde_json::from_str(include_str!("../examples/endpoint_edits.json")).unwrap();
    let built = c.ok("build_model", plan);
    for (i, length) in [(3, 30.), (4, 5. * std::f64::consts::PI), (5, 25.)] {
        let row = &built["result"]["steps"][i as usize]["endpoint"];
        assert!(row["constraints_preserved"].as_u64().unwrap() >= 1);
        assert_eq!(row["dimensions_preserved"], 1);
        assert!((row["retained_length_mm"].as_f64().unwrap() - length).abs() < 1e-5);
    }
    let key = &built["document"]["document_id"];
    let mut probe = json!({"document_id":key,"sketch":"TrimDemo","geometry_version":built["result"]["geometry_version"],
        "edit":{"entity":{"kind":"line","index":1},"mode":"extend","end":"end","expected":{"kind":"line","start":[0,5],"end":[30,5]},"target":{"kind":"distance","distance_mm":3}}});
    let ok = c.ok("probe_endpoint", probe.clone());
    assert_eq!(ok["fits"], true, "{ok}");
    assert_eq!(ok["rollback_verified"], true);
    probe["edit"]["expected"]["end"] = json!([33, 5]);
    let bad = c.ok("probe_endpoint", probe);
    assert_eq!(bad["fits"], false);
    assert_eq!(bad["rollback_verified"], true);
    let info = c.ok(
        "sketch_info",
        json!({"document_id":key,"sketch":"TrimDemo","kind":"line"}),
    );
    assert_eq!(info["total"], 4);
    let slices: Value =
        serde_json::from_str(include_str!("../examples/curve_slices.json")).unwrap();
    let cut = c.ok("build_model", slices);
    for (i, kind, count) in [
        (1, "fixed_spline", 1),
        (2, "elliptical_arc", 3),
        (3, "arc", 2),
    ] {
        let row = &cut["result"]["steps"][i as usize]["sliced"];
        assert_eq!(row["result_kind"], kind);
        assert_eq!(row["segments"].as_array().unwrap().len(), count);
        let info = c.ok(
            "sketch_info",
            json!({"document_id":cut["document"]["document_id"],"sketch":"Curves","kind":kind}),
        );
        assert_eq!(info["total"], count);
    }
}

#[test]
#[ignore = "Requires Inventor 2023 Design Data XLS files"]
fn fastener_data() {
    let mut c = Client::new();
    let threads = c.ok("fastener_catalog", json!({"table":"thread"}));
    for key in [
        "NPT",
        "ISO Metric profile",
        "BSP Taper",
        "DIN Pipe Threads",
        "JIS Pipe Threads",
    ] {
        assert!(threads["sheets"].as_array().unwrap().contains(&json!(key)));
    }
    let tap = c.ok(
        "fastener_catalog",
        json!({"table":"thread","sheet":"ISO Metric profile","search":"M6x1"}),
    );
    let m = tap["items"]
        .as_array()
        .unwrap()
        .iter()
        .find(|e| e["designation"] == "M6x1" && e["internal_class"] == "6H")
        .unwrap();
    assert_eq!(m["tap_drill_mm"], 5.0);
    assert_eq!(m["pitch_mm"], 1.0);
    let npt = c.ok("fastener_catalog", json!({"table":"thread","sheet":"NPT"}));
    assert_eq!(npt["tapered"], true);
    let first = &npt["items"][0];
    assert!(
        (first["pitch_mm"].as_f64().unwrap() * first["tpi"].as_f64().unwrap() - 25.4).abs() < 0.001
    );
    let clearance = c.ok(
        "fastener_catalog",
        json!({"table":"clearance","sheet":"ISO","search":"M6"}),
    );
    let m = clearance["items"]
        .as_array()
        .unwrap()
        .iter()
        .find(|e| e["size"] == "M6")
        .unwrap();
    assert_eq!(m["normal_mm"], 6.6);
    let plan = json!({"steps":[{"op":"hole","input":{"name":"H","plane":"XY","centers_mm":[[0,0]],"direction":"positive","clearance":{"standard":"ISO","fastener":m["fastener"],"size":"M6","fit":"normal"}}}]});
    assert_eq!(c.ok("validate_model", plan)["valid"], true);
}
#[test]
fn solid_checks() {
    let mut c = Client::new();
    let run = |c: &mut Client, op: &str, input: Value| {
        c.call(
            "validate_model",
            json!({"document_id":"sample","steps":[{"op":op,"input":input}]}),
        )["result"]["isError"]
            == true
    };
    for (op, v) in [
        (
            "shell",
            json!({"name":"S","body":1,"open_faces":[1],"side":"inside","thickness_mm":2,"thickness_sets":[{"faces":[1],"thickness_mm":3}]}),
        ),
        (
            "solid_sweep",
            json!({"name":"Cut","tool":1,"path":"P","operation":"cut","affected_bodies":[1]}),
        ),
        (
            "coil",
            json!({"name":"C","axis":"Z","sketch":"A","pitch_mm":4,"turns":5,"height_mm":20,"clockwise":true,"operation":"join"}),
        ),
        (
            "blend",
            json!({"name":"F","body":1,"shape":{"kind":"round","groups":[{"kind":"variable","edges":[1],"start_mm":1,"end_mm":2,"stations":[{"edge":2,"fraction":0.5,"radius_mm":3}]}]}}),
        ),
        (
            "pattern",
            json!({"name":"P","bodies":[1],"operation":"new_body","suppress":[1],"layout":{"kind":"linear","axis":"X","count":4,"spacing_mm":10}}),
        ),
        (
            "loft",
            json!({"name":"L","sections":["A","B"],"operation":"join","rails":["R"],"centerline":"Center"}),
        ),
        (
            "hole",
            json!({"name":"H","plane":"XY","direction":"positive","centers_mm":[[0,0]],"tip_deg":118,"diameter_mm":5}),
        ),
    ] {
        assert!(run(&mut c, op, v), "{op}");
    }
    for (op, v) in [
        (
            "coil",
            json!({"name":"C","axis":"Z","sketch":"A","turns":5,"height_mm":20,"clockwise":false,"operation":"join","flat_start":{"transition_deg":90,"flat_deg":120}}),
        ),
        (
            "hole",
            json!({"name":"H","plane":"XY","direction":"positive","placement":{"kind":"concentric","body":1,"edge":2},"tap":{"standard":"NPT","designation":"1/8","tapered":true}}),
        ),
        (
            "hole",
            json!({"name":"H","plane":"XY","direction":"positive","placement":{"kind":"linear","body":1,"edges":[1,2],"distances_mm":[3,4],"bias_mm":[3,4,0]},"tip_deg":118,"diameter_mm":5,"to_face":{"body":1,"face":2}}),
        ),
        (
            "blend",
            json!({"name":"F","body":1,"shape":{"kind":"chamfer","edges":[4],"reference_face":1,"distance_mm":2,"angle_deg":30}}),
        ),
        (
            "draft",
            json!({"name":"D","body":1,"faces":[1,2],"angle_deg":1,"method":{"kind":"fixed_edges","edges":[1,2],"pull_axis":"Z"}}),
        ),
    ] {
        assert!(!run(&mut c, op, v), "{op}");
    }
}

#[test]
#[ignore = "Uses local Inventor Web sample via Apprentice"]
fn closed_cube_gap_screen() {
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    let source = json!({"path":std::path::Path::new(&root).join("my_part1.ipt")});
    let mut c = Client::new();
    let gaps = c.ok(
        "surface_gaps",
        json!({"source":source,"first":{"body":1},"tolerance_mm":0.1}),
    );
    assert_eq!(gaps["single_face_edges"], json!([0, 0]));
    assert_eq!(gaps["total"], 0);
}
#[test]
fn surface_validation() {
    let mut c = Client::new();
    for edit in [
        json!({"action":"offset","name":"O","target":{"body":1},"faces":[1],"distance_mm":0,"direction":"positive"}),
        json!({"action":"ruled","name":"R","target":{"body":1},"edge_face_pairs":[[1,3],[2,3]],"rule":"sweep","axis":"Y","distance_mm":8}),
        json!({"action":"sculpt","name":"S","boundaries":[{"direction":"positive","work_surface":1}],"operation":"new_body"}),
        json!({"action":"trim","name":"T","target":{"work_surface":1,"body":1},"faces":[1],"plane":"XY","discard_at_mm":[0,0,-1]}),
    ] {
        assert_eq!(
            c.ok(
                "validate_model",
                json!({"steps":[{"op":"surface","input":{"edit":edit}}]})
            )["valid"],
            true
        );
    }
    for (edit, reason) in [
        (
            json!({"action":"stitch","name":"K","work_surfaces":[1,1],"keep_surface":false,"tolerance_mm":0.01}),
            "Duplicate",
        ),
        (
            json!({"action":"patch","name":"P","target":{"body":1},"edges":[1],"continuity":"g0","tangent_weight":1}),
            "Invalid patch",
        ),
        (
            json!({"action":"trim","target":{"body":1},"name":"T","plane":"XY","faces":[1],"discard_at_mm":[0,0,0]}),
            "requires work_surface",
        ),
    ] {
        rejected(
            &mut c,
            json!([{"op":"surface","input":{"edit":edit}}]),
            reason,
        );
    }
}

#[test]
#[ignore = "Uses real Inventor 2023 sample files through Apprentice"]
fn body_measurements() {
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    let mut c = Client::new();
    for file in ["my_part1.ipt", "bevel_gear-1.ipt", "scissor_spring-1.ipt"] {
        let path = std::path::Path::new(&root).join(file);
        let before = std::fs::read(&path).unwrap();
        let arg = json!({"source":{"path":path},"body":1});
        let r = c.ok("body_metrics", arg.clone());
        eprintln!("{file} {r}");
        assert_eq!(r["closed_solid"], true);
        let mut rows = 0;
        loop {
            let mut page = arg.clone();
            page["offset"] = json!(rows);
            let regions = c.ok("recognize_geometry", page);
            for v in regions["items"].as_array().unwrap() {
                assert!(v["candidate"].is_string(), "{file} {v}");
                rows += 1;
            }
            if regions["next_offset"].is_null() {
                break;
            }
        }
        assert_eq!(r["faces"], rows);
        if file == "my_part1.ipt" {
            assert_eq!(r["face_types"]["plane"], 6);
            assert_eq!(r["oriented_box"]["lengths_mm"], json!([50.8, 50.8, 50.8]));
            assert!((r["physical"]["volume_mm3"].as_f64().unwrap() - 131096.512).abs() < 0.01);
            assert!((r["area_mm2"].as_f64().unwrap() - 6. * 2580.64).abs() < 0.01);
            let mut arg = arg;
            arg["small_area_mm2"] = json!(2600);
            assert_eq!(c.ok("body_metrics", arg)["tiny_count"], 6);
        }
        assert_eq!(before, std::fs::read(&path).unwrap());
    }
}
#[test]
fn direct_checks() {
    let mut c = Client::new();
    for (edit, msg) in [
        (
            json!({"action":"rotate","name":"R","body":1,"faces":[2],"origin_mm":[0,0,0],"axis":[0,0,0],"angle_deg":45}),
            "Zero direction",
        ),
        (
            json!({"action":"scale_copy","name":"S","body":1,"factors":[2,0,1],"center_mm":[0,0,0]}),
            "Invalid scale",
        ),
        (
            json!({"action":"cylinder_radius","name":"B","body":1,"face":1,"radius_mm":-5}),
            "Dimensions",
        ),
    ] {
        rejected(
            &mut c,
            json!([{"op":"direct_edit","input":{"edit":edit}}]),
            msg,
        );
    }
}

#[test]
fn automation_contracts() {
    let temp = tempfile::tempdir().unwrap();
    let mut c = Client::with_keys(Some(temp.path()));
    let mut plan = json!({"parameters":[{"name":"Pitch","expression":"Width / 3"},{"name":"Width","expression":"100 mm"},{"name":"Center","expression":"Pitch + Width"}]});
    let r = c.ok("analyze_formulas", plan.clone());
    assert_eq!(r["order"], json!(["Width", "Pitch", "Center"]));
    assert_eq!(r["acyclic"], true);
    plan["parameters"][1]["expression"] = json!("Center + 1 mm");
    let r = c.ok("analyze_formulas", plan);
    assert_eq!(r["acyclic"], false);
    assert_eq!(
        r["cycle"][0],
        r["cycle"].as_array().unwrap().last().unwrap().clone()
    );
    let plan: Value = serde_json::from_str(include_str!("../examples/flange.json")).unwrap();
    let saved = c.ok("record_recipe", json!({"recipe":plan}));
    let path = std::path::Path::new(saved["path"].as_str().unwrap());
    assert!(path.starts_with(temp.path()));
    let recorded: Value = serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap();
    assert_eq!(plan["steps"], recorded["steps"]);
    assert_eq!(c.ok("validate_model", recorded)["valid"], true);
    assert_eq!(saved["sha256"].as_str().unwrap().len(), 64);
}
#[test]
#[ignore = "Needs a licensed empty editor. Generates a part, a workbook, parameter snapshots and a PNG."]
fn live_automation() {
    let dir = tempfile::tempdir().unwrap().keep();
    let mut c = Client::with_keys(Some(&dir));
    assert_eq!(c.ok("status", json!({}))["visible_documents"], 0);
    let plan: Value = serde_json::from_str(include_str!("../examples/flange.json")).unwrap();
    let saved = c.ok("record_recipe", json!({"recipe":plan}));
    let request = json!({"path":saved["path"],"sha256":saved["sha256"],"request_id":"test-run-1","visual_check":true});
    let built = c.ok("play_recipe", request.clone());
    assert!(built["output"]["preview"]["path"].is_string());
    assert_eq!(c.ok("play_recipe", request)["cached"], true);
    assert_eq!(c.ok("status", json!({}))["visible_documents"], 1);
    let id = &built["output"]["document"]["document_id"];
    let preview = &built["output"]["preview"];
    let before = json!({"kind":"png","path":preview["path"],"sha256":preview["sha256"]});
    let view = json!({"kind":"viewport","document_id":id});
    let initial=c.ok("visual_compare",json!({"before":before,"after":view,"options":{"allowed_percent":0.5,"channel_tolerance":4}}));
    assert_eq!(initial["pass"], true, "{initial}");
    let snap = json!({"document_id":id,"names":["MCP_Outside"]});
    let start = c.ok("snapshot_parameters", snap.clone());
    let changes = json!({"document_id":id,"changes":[{"name":"MCP_Outside","expected":start["snapshot"]["parameters"][0]["expression"],"expression":"108 mm","min_mm":100,"max_mm":110}]});
    c.ok("batch_parameters", changes);
    let diff = c.ok(
        "visual_compare",
        json!({"before":before,"after":view,"options":{"channel_tolerance":4}}),
    );
    assert_eq!(diff["pass"], false);
    let next = c.ok("snapshot_parameters", snap.clone());
    assert_ne!(start["sha256"], next["sha256"]);
    c.ok("restore_parameters",json!({"document_id":id,"path":start["path"],"sha256":start["sha256"],"current_sha256":next["sha256"]}));
    assert_eq!(c.ok("snapshot_parameters", snap)["sha256"], start["sha256"]);
    let x = c.ok(
        "design_export",
        json!({"document_id":id,"name":"Dimensions","names":["MCP_Outside"]}),
    );
    let preview = c.ok(
        "design_preview",
        json!({"path":x["path"],"variant":"Variant A"}),
    );
    assert_eq!(preview["changes"], json!([]));
    let value = &start["snapshot"]["parameters"][0];
    let workbook = dir.join("sync-source.xlsx");
    let units = value["units"].as_str().unwrap();
    design_file(
        &workbook,
        &[[
            "MCP_Outside",
            value["expression"].as_str().unwrap(),
            units,
            "108 mm",
            "140 mm",
        ]],
    );
    let review = json!({"path":workbook,"variant":"Standard","document_id":id,"baseline_sha256":x["baseline_sha256"]});
    let comparison = c.ok("design_compare", review.clone());
    assert_eq!(comparison["model_updates"], json!(["MCP_Outside"]));
    let saved=c.ok("design_sync",json!({"review":review,"fingerprint":comparison["fingerprint"],"watch":{"interval_seconds":2,"duration_seconds":60}}));
    assert_eq!(saved["model_written"], true);
    assert_eq!(saved["watch"]["running"], true, "{saved}");
    let book = std::path::Path::new(saved["watch"]["path"].as_str().unwrap());
    let source = std::fs::read(saved["output"]["snapshot"]["path"].as_str().unwrap()).unwrap();
    let synced: Value = serde_json::from_slice(&source).unwrap();
    let old = synced["parameters"][0]["expression"].as_str().unwrap();
    design_file(book, &[["MCP_Outside", old, units, "110 mm", "140 mm"]]);
    let wait = |c: &mut Client, n: u64| -> Value {
        for _ in 0..100 {
            std::thread::sleep(std::time::Duration::from_millis(200));
            let state = c.ok("design_watch_status", json!({}));
            assert_eq!(state["running"], true, "{state}");
            if state["revisions"] == n {
                return state;
            }
        }
        panic!("Timed out waiting for revision {n}")
    };
    let first = wait(&mut c, 1);
    assert_eq!(first["last_event"]["model_written"], true);
    let current = c.ok(
        "snapshot_parameters",
        json!({"document_id":id,"names":["MCP_Outside"]}),
    );
    let value = &current["snapshot"]["parameters"][0]["expression"];
    assert!(value.as_str().unwrap().starts_with("110"));
    c.ok("batch_parameters",json!({"document_id":id,"changes":[{"name":"MCP_Outside","expected":value,"expression":"112 mm"}]}));
    let second = wait(&mut c, 2);
    assert_eq!(second["last_event"]["model_written"], false);
    c.ok(
        "stop_design_watch",
        json!({"watch_id":saved["watch"]["watch_id"]}),
    );
    let state=c.ok("design_compare",json!({"document_id":id,"path":book,"variant":"Standard","baseline_sha256":second["baseline_sha256"]}));
    assert_eq!(state["changed"], false);
    let large = c.ok("design_preview", json!({"path":book,"variant":"Large"}));
    assert_eq!(large["changes"][0]["expression"], "140 mm");
    assert!(
        large["changes"][0]["expected"]
            .as_str()
            .unwrap()
            .starts_with("112")
    );
}

#[test]
fn cage_export() {
    let dir = tempfile::tempdir().unwrap();
    let mut c = Client::with_keys(Some(dir.path()));
    let plan: Value = serde_json::from_str(include_str!("../examples/housing.json")).unwrap();
    let input = &plan["steps"][0]["input"];
    let v = c.ok("cage_plan", json!({"shape":input["shape"]}));
    assert_eq!(v["triangles"], 320);
    assert_eq!(v["page"]["next_offset"], 64);
    let s = c.ok("cage_stl", input.clone());
    let bytes = std::fs::read(s["file"].as_str().unwrap()).unwrap();
    assert_eq!(bytes.len(), 84 + 50 * 320);
    assert_eq!(u32::from_le_bytes(bytes[80..84].try_into().unwrap()), 320);
    use sha2::Digest;
    assert_eq!(
        s["sha256"],
        sha2::Sha256::digest(bytes)
            .iter()
            .map(|b| format!("{b:02x}"))
            .collect::<String>()
    );
    let r=c.call("cage_plan",json!({"shape":{"seed":{"kind":"custom","vertices_mm":[[0,0,0],[1,0,0],[0,1,0],[0,0,1]],"faces":[[1,2,3],[2,3,4],[1,3,4],[4,2,1]]}}}));
    assert_eq!(r["result"]["isError"], true);
}

#[test]
#[ignore = "Inventor 2023 samples via Apprentice"]
fn part_quality() {
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    let src = |name: &str| json!({"path":std::path::Path::new(&root).join(name)});
    let cube = src("my_part1.ipt");
    let mut c = Client::new();
    let near = |v: &Value, x: f64| assert!((v.as_f64().unwrap() - x).abs() < 1e-5, "{v} != {x}");
    for file in ["my_part1.ipt", "bevel_gear-1.ipt", "scissor_spring-1.ipt"] {
        let source = src(file);
        let r = c.ok(
            "analyze_body",
            json!({"source":source,"body":1,"density_kg_m3":1000.0}),
        );
        eprintln!(
            "{file} {} {} {}",
            r["facet_count"], r["integrals"]["volume_mm3"], r["wall"]["minimum_sample_mm"]
        );
        assert!(r["integrals"]["volume_mm3"].as_f64().unwrap() > 0.);
        if source == cube {
            near(&r["wall"]["minimum_sample_mm"], 50.8);
            near(&r["draft"]["below_abs_threshold_mm2"], 4. * 50.8 * 50.8);
            near(&r["integrals"]["volume_mm3"], 131096.512);
            near(&r["integrals"]["mass_kg"], 0.131096512);
            near(
                &r["integrals"]["inertia_kg_mm2"][0][0],
                0.131096512 * 50.8 * 50.8 / 6.,
            );
            assert_eq!(r["intersections"]["candidate_facet_pairs"], json!([]));
            let s = c.ok(
                "section_body",
                json!({"source":source,"body":1,"point_mm":[0,0,0],"normal":[0,0,1]}),
            );
            near(&s["length_mm"], 203.2);
            assert_eq!(s["segment_count"], 8);
            let p = &s["properties"];
            assert_eq!(p["closed_loops"], 1, "{s}");
            near(&p["area_mm2"], 50.8f64.powi(2));
            near(&p["ix_mm4"], 50.8f64.powi(4) / 12.);
            for i in 0..3 {
                near(&p["centroid_mm"][i], 0.);
            }
            let oblique = c.ok(
                "section_body",
                json!({"source":source,"body":1,"point_mm":[0,0,0],"normal":[1,1,1]}),
            );
            near(
                &oblique["properties"]["area_mm2"],
                50.8f64.powi(2) * 3. * 3f64.sqrt() / 4.,
            );
            let face = c.ok(
                "section_body",
                json!({"source":source,"body":1,"point_mm":[0,0,25.4],"normal":[0,0,1]}),
            );
            assert_eq!(face["properties"]["available"], false);
        }
        let diff = c.ok(
            "compare_bodies",
            json!({"before":cube,"after":source,"before_body":1,"after_body":1}),
        );
        if source == cube {
            near(&diff["before_to_after"]["max_mm"], 0.);
            near(&diff["volume_change_mm3"], 0.);
        } else {
            assert!(diff["before_to_after"]["max_mm"].as_f64().unwrap() > 0.1);
        }
    }
}

#[test]
fn offline_views() {
    use base64::{Engine, engine::general_purpose::STANDARD};
    let mut c = Client::new();
    let shape = json!({"seed":{"kind":"sphere","radius_mm":20,"segments":24,"rings":16}});
    let mut hashes = std::collections::HashSet::new();
    for style in ["shaded", "zebra", "draft"] {
        let r = c.call(
            "render_body",
            json!({"shape":shape,"style":style,"size":256}),
        );
        let image = &r["result"]["content"][0];
        assert_eq!(image["mimeType"], "image/png", "{r}");
        let data = STANDARD.decode(image["data"].as_str().unwrap()).unwrap();
        let mut reader = png::Decoder::new(std::io::Cursor::new(&data))
            .read_info()
            .unwrap();
        let mut buf = vec![0; reader.output_buffer_size().unwrap()];
        let info = reader.next_frame(&mut buf).unwrap();
        assert_eq!((info.width, info.height), (256, 256));
        assert!(
            buf.as_chunks::<3>()
                .0
                .iter()
                .filter(|p| **p != [238, 243, 247])
                .count()
                > 24000
        );
        assert!(hashes.insert(data));
    }
    assert_eq!(
        c.call("render_body", json!({"shape":shape,"size":20000}))["result"]["isError"],
        true
    );
}

fn check_outputs(saved: &Value, kinds: &[&str]) {
    let items = saved["outputs"].as_array().unwrap();
    assert_eq!(items.len(), kinds.len());
    for (item, kind) in items.iter().zip(kinds) {
        let data = std::fs::read(item["path"].as_str().unwrap()).unwrap();
        assert_eq!(data.len() as u64, item["bytes"].as_u64().unwrap());
        assert!(data.len() > 100);
        match *kind {
            "png" => assert!(data.starts_with(b"\x89PNG\r\n\x1a\n")),
            "pdf" => assert!(data.starts_with(b"%PDF-")),
            "step" => assert!(data.windows(10).any(|w| w == b"ISO-10303-")),
            "dxf" => assert!(data.windows(8).any(|w| w == b"ENTITIES")),
            "ipt" | "idw" | "iam" => assert!(data.starts_with(b"\xd0\xcf\x11\xe0\xa1\xb1\x1a\xe1")),
            _ => panic!("Unexpected format {kind}"),
        }
    }
}
#[test]
#[ignore = "One clean, licensed Inventor 2023 session. Leaves all generated scenario documents open."]
fn live_acceptance() {
    clean_session();
    live_automation();
    scenario_history();
    scenario_modeling();
    scenario_spatial();
    scenario_design();
    scenario_drafting();
    scenario_plastic();
    scenario_rule_fillet();
}
#[test]
fn modeling_extensions() {
    let mut c = Client::new();
    let mut plan: Value =
        serde_json::from_str(include_str!("../examples/thread_cut.json")).unwrap();
    plan["steps"][2]["input"]["frame"] =
        json!({"origin_mm":[0,0,0],"direction":[0,0,1],"radial":[0,1,0]});
    assert_eq!(c.ok("validate_model", plan.clone())["valid"], true);
    plan["steps"][2]["input"]["frame"]["radial"] = json!([0, 0, 1]);
    rejected(&mut c, plan["steps"].clone(), "perpendicular");
    let mut recipe = json!({"steps":[{"op":"sketch","input":{"plane":"XY","name":"S","entities":[{"kind":"circle","center":[0,0],"diameter_mm":10}]}},{"op":"modify_sketch","input":{"sketch":"S","edit":{"action":"open_circle","circle":1,"start_deg":10,"sweep_deg":120}}}]});
    assert_eq!(c.ok("validate_model", recipe.clone())["valid"], true);
    recipe["steps"][1]["input"]["edit"]["sweep_deg"] = json!(360);
    rejected(&mut c, recipe["steps"].clone(), "circle arc angles");
}

#[test]
#[ignore = "Uses real Apprentice faces and edges"]
fn surface_evaluation() {
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    let mut c = Client::new();
    let src = |file: &str| json!({"path":std::path::Path::new(&root).join(file)});
    let cube = src("my_part1.ipt");
    let b = json!({"body":1});
    for face in 1..=6 {
        let r = c.ok(
            "probe_face",
            json!({"source":cube,"target":b,"face":face,"near_mm":[0,0,0]}),
        );
        assert_eq!(r["type"], "plane");
        assert_eq!(r["principal_radius_mm"], json!([null, null]));
        let dot = (0..3)
            .map(|i| r["point_mm"][i].as_f64().unwrap() * r["normal"][i].as_f64().unwrap())
            .sum::<f64>();
        assert!((dot - 25.4).abs() < 1e-6, "{r}");
    }
    let gap = |c: &mut Client, second: i32| {
        c.ok("edge_gap",json!({"source":cube,"first":b,"second":b,"first_edge":1,"second_edge":second,"tolerance_mm":0.01}))
    };
    assert_eq!(gap(&mut c, 1)["within_sample_tolerance"], true);
    assert_eq!(gap(&mut c, 2)["within_sample_tolerance"], false);
    let spring = src("scissor_spring-1.ipt");
    let rows = c.ok(
        "file_geometry",
        json!({"path":spring["path"],"body":1,"selection":"faces"}),
    );
    let (i, f) = rows["items"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
        .find(|(_, f)| f["type"] == "cylinder")
        .unwrap();
    let r = c.ok("probe_face", json!({"source":spring,"target":b,"face":i+1}));
    assert!(
        (r["principal_radius_mm"][0].as_f64().unwrap() - f["radius_mm"].as_f64().unwrap()).abs()
            < 1e-5
    );
}

#[test]
#[ignore = "Native curve lengths require Inventor 2023 Apprentice and Web samples"]
fn path_stations() {
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    let mut c = Client::new();
    let mut arcs = 0;
    for name in ["my_part1.ipt", "bevel_gear-1.ipt", "scissor_spring-1.ipt"] {
        let path = std::path::Path::new(&root).join(name);
        let edges = c.ok(
            "file_geometry",
            json!({"path":path,"body":1,"selection":"edges"}),
        );
        let mut count = 0;
        for (i, e) in edges["items"].as_array().unwrap().iter().enumerate() {
            if name != "my_part1.ipt" && e["radius_mm"].is_null() {
                continue;
            }
            let mut args = json!({"source":{"path":path},"target":{"body":1},"edges":[i+1],"spacing":{"kind":"fit_path","count":5}});
            let r = c.ok("curve_stations", args.clone());
            let n = r["length_mm"].as_f64().unwrap();
            let point = |v: &Value| serde_json::from_value::<[f64; 3]>(v.clone()).unwrap();
            let dist = |a: [f64; 3], b: [f64; 3]| {
                a.iter()
                    .zip(b)
                    .map(|(x, y)| (x - y).powi(2))
                    .sum::<f64>()
                    .sqrt()
            };
            let points = r["stations"].as_array().unwrap();
            assert_eq!(points.len(), 5);
            if name == "my_part1.ipt" {
                assert!((n - 50.8).abs() < 1e-6);
                args["reverse_first"] = json!(true);
                let reverse = c.ok("curve_stations", args);
                assert!(
                    dist(
                        point(&points[0]["at_mm"]),
                        point(&reverse["stations"][4]["at_mm"])
                    ) < 1e-6
                );
                for ab in points.windows(2) {
                    assert!(
                        (dist(point(&ab[0]["at_mm"]), point(&ab[1]["at_mm"])) - 12.7).abs() < 1e-6
                    );
                }
            } else {
                let radius = e["radius_mm"].as_f64().unwrap();
                let center = point(&e["center_mm"]);
                let step = n / if r["closed"] == true { 5. } else { 4. };
                for p in points {
                    let at = point(&p["at_mm"]);
                    let dir = point(&p["tangent"]);
                    assert!((dist(at, center) - radius).abs() < 1e-5);
                    assert!(
                        (0..3)
                            .map(|j| (at[j] - center[j]) * dir[j])
                            .sum::<f64>()
                            .abs()
                            < 1e-5
                    );
                }
                for ab in points.windows(2) {
                    assert!(
                        (dist(point(&ab[0]["at_mm"]), point(&ab[1]["at_mm"]))
                            - 2. * radius * (step / (2. * radius)).sin())
                        .abs()
                            < 1e-5
                    );
                }
                arcs += 1;
            }
            count += 1;
            if count == 3 {
                break;
            }
        }
    }
    assert!(arcs > 0);
}

#[test]
fn sheet_finish_contracts() {
    let mut c = Client::new();
    let plan = |f: Value| json!({"document_id":"existing","steps":[{"op":"sheet_feature","input":{"name":"Finish","feature":f}}]});
    let invoke = |c: &mut Client, v: Value| c.ok("validate_model", plan(v));
    for ok in [
        json!({"kind":"corner","body":1,"edges":[1,2],"ripped":false,"gap_mm":0.5,"style":"overlap","overlap_percent":60,"measure":"maximum","aligned":true}),
        json!({"kind":"corner","body":1,"edges":[1],"ripped":true,"gap_mm":0}),
        json!({"kind":"corner_round","body":1,"groups":[{"edges":[1,2],"radius_mm":4},{"edges":[3],"radius_mm":2}]}),
        json!({"kind":"corner_chamfer","body":1,"bevel":{"kind":"distance","edges":[1,2],"distance_mm":3}}),
        json!({"kind":"corner_chamfer","body":1,"bevel":{"kind":"distance_angle","edges":[1],"face":3,"distance_mm":3,"angle_deg":60}}),
        json!({"kind":"corner_chamfer","body":1,"bevel":{"kind":"two_distances","edge":2,"face":1,"first_mm":3,"second_mm":5}}),
        json!({"kind":"rip","body":1,"face":1,"mode":{"kind":"face_extents"}}),
        json!({"kind":"rip","body":1,"face":2,"mode":{"kind":"single_point","point":{"kind":"vertex","index":3},"gap_mm":1,"side":"symmetric"}}),
        json!({"kind":"rip","body":1,"face":2,"mode":{"kind":"point_to_point","from":{"kind":"work_point","name":"P"},"to":{"kind":"sketch_point","sketch":"Top","index":3},"gap_mm":0.5,"side":"negative"}}),
    ] {
        assert_eq!(invoke(&mut c, ok)["requires_sheet_metal"], true)
    }
    let r = invoke(
        &mut c,
        json!({"kind":"rip","body":2,"face":4,"mode":{"kind":"single_point","point":{"kind":"spatial_point","path":"Rail","index":3},"side":"positive","gap_mm":1}}),
    );
    assert_eq!(r["existing_references"], json!(["path Rail"]));
    for bad in [
        json!({"kind":"corner","body":1,"edges":[1],"ripped":false}),
        json!({"kind":"corner","body":1,"edges":[1,1],"ripped":true}),
        json!({"kind":"corner","body":1,"edges":[1,2],"ripped":false,"style":"no_overlap","overlap_percent":30}),
        json!({"kind":"corner","body":1,"edges":[1,2],"ripped":false,"style":"overlap","overlap_percent":120}),
        json!({"kind":"corner","body":1,"edges":[1,2],"ripped":false,"gap_mm":-1}),
        json!({"kind":"corner_round","body":1,"groups":[]}),
        json!({"kind":"corner_round","body":1,"groups":[{"edges":[1,2],"radius_mm":3},{"edges":[2,3],"radius_mm":4}]}),
        json!({"kind":"corner_round","body":1,"groups":[{"edges":[1],"radius_mm":0}]}),
        json!({"kind":"corner_round","body":1,"groups":[{"edges":[],"radius_mm":3}]}),
        json!({"kind":"corner_chamfer","body":1,"bevel":{"kind":"distance_angle","edges":[2],"face":1,"distance_mm":2,"angle_deg":90}}),
        json!({"kind":"corner_chamfer","body":1,"bevel":{"kind":"two_distances","edge":2,"face":0,"first_mm":3,"second_mm":4}}),
        json!({"kind":"corner_chamfer","body":1,"bevel":{"kind":"distance","edges":[1,1],"distance_mm":3}}),
        json!({"kind":"rip","body":1,"face":1,"mode":{"kind":"face_extents","gap_mm":1}}),
        json!({"kind":"rip","body":1,"face":1,"mode":{"kind":"single_point","point":{"kind":"vertex","index":0},"gap_mm":1,"side":"positive"}}),
        json!({"kind":"rip","body":1,"face":1,"mode":{"kind":"point_to_point","from":{"kind":"work_point","name":"Pin"},"to":{"kind":"work_point","name":"PIN"},"gap_mm":1,"side":"positive"}}),
    ] {
        let r = c.call("validate_model", plan(bad.clone()));
        assert_eq!(r["result"]["isError"], true, "{bad} -> {r}");
    }
}

#[test]
fn lofted_sheet_contracts() {
    let mut c = Client::new();
    let recipe: Value =
        serde_json::from_str(include_str!("../examples/sheet_transition.json")).unwrap();
    for output in [
        json!({"kind":"die_formed"}),
        json!({"kind":"chord_tolerance","tolerance_mm":0.005}),
        json!({"kind":"facet_angle","angle_deg":10}),
        json!({"kind":"facet_distance","distance_mm":8}),
    ] {
        let mut p = recipe.clone();
        p["steps"][3]["input"]["feature"]["output"] = output;
        let v = c.ok("validate_model", p);
        assert_eq!(v["requires_sheet_metal"], true);
        assert_eq!(v["existing_references"], json!([]));
    }
    let input = &recipe["steps"][3]["input"];
    let mut join = input.clone();
    join["feature"]["join_body"] = json!(1);
    join["feature"]
        .as_object_mut()
        .unwrap()
        .remove("thickness_mm");
    let plan = json!({"document_id":"existing","steps":[{"op":"sheet_feature","input":join}]});
    let v = c.ok("validate_model", plan);
    assert_eq!(v["existing_references"].as_array().unwrap().len(), 2);
    for (key, value) in [
        ("join_body", json!(1)),
        ("output", json!({"kind":"facet_angle","angle_deg":180})),
        ("output", json!({"kind":"facet_distance","distance_mm":0})),
        ("output", json!({"kind":"die_formed","tolerance_mm":1})),
        (
            "output",
            json!({"kind":"chord_tolerance","tolerance_mm":-1}),
        ),
        (
            "profiles",
            json!([
                input["feature"]["profiles"][0],
                input["feature"]["profiles"][0]
            ]),
        ),
        ("profiles", json!([input["feature"]["profiles"][0]])),
        (
            "profiles",
            json!([input["feature"]["profiles"][0],{"sketch":"UpperArc","curves":[{"kind":"point","index":1}]}]),
        ),
        (
            "profiles",
            json!([input["feature"]["profiles"][0],{"sketch":"Missing","curves":[{"kind":"arc","index":1}]}]),
        ),
    ] {
        let mut p = recipe.clone();
        p["steps"][3]["input"]["feature"][key] = value;
        assert_eq!(
            c.call("validate_model", p)["result"]["isError"],
            true,
            "{key}"
        );
    }
}

#[test]
fn sheet_contracts() {
    let mut c = Client::new();
    let mut model: Value =
        serde_json::from_str(include_str!("../examples/sheet_channel.json")).unwrap();
    assert_eq!(
        c.ok("validate_model", model.clone())["requires_sheet_metal"],
        true
    );
    let mut cases = vec![
        json!({"kind":"face","sketch":"S","thickness_mm":1.5}),
        json!({"kind":"flange","body":1,"edges":[1,2],"angle_deg":90,"height_mm":20}),
        json!({"kind":"bend","body":1,"edges":[3,5]}),
        json!({"kind":"fold","sketch":"S","line":1,"angle_deg":90,"location":"center"}),
        json!({"kind":"cut","sketch":"S","extent":{"kind":"across_bends","distance_mm":2}}),
        json!({"kind":"unfold","body":1,"stationary_face":2,"bends":[1]}),
        json!({"kind":"refold","body":1,"stationary_face":2}),
        json!({"kind":"hem","body":1,"edges":[2],"style":{"kind":"rolled","radius_mm":2,"angle_deg":270}}),
    ];
    let invoke = |f: Value| json!({"document_id":"existing","steps":[{"op":"sheet_feature","input":{"name":"Test","feature":f}}]});
    for input in cases.drain(..) {
        assert_eq!(
            c.ok("validate_model", invoke(input))["requires_sheet_metal"],
            true
        );
    }
    for bad in [
        json!({"kind":"bend","body":1,"edges":[2,3,4]}),
        json!({"kind":"flange","body":1,"edges":[1,1],"angle_deg":90,"height_mm":20}),
        json!({"kind":"fold","sketch":"S","line":1,"angle_deg":180}),
        json!({"kind":"hem","body":1,"edges":[2],"style":{"kind":"single","length_mm":2,"gap_mm":-1}}),
    ] {
        assert_eq!(
            c.call("validate_model", invoke(bad))["result"]["isError"],
            true
        );
    }
    model["steps"][1]["input"]["feature"]["thickness_mm"] = json!(-1);
    rejected(&mut c, model["steps"].clone(), "Dimensions");
}
#[test]
fn curve_pattern_contract() {
    let mut c = Client::new();
    let mut model: Value =
        serde_json::from_str(include_str!("../examples/arc_array.json")).unwrap();
    for spacing in [
        json!({"kind":"fixed","count":4,"pitch_mm":5}),
        json!({"kind":"fitted","count":4,"span_mm":30}),
        json!({"kind":"stations","distances_mm":[5,15,30]}),
    ] {
        model["steps"][5]["input"]["layout"]["spacing"] = spacing;
        assert_eq!(
            c.ok("validate_model", model.clone())["requires_sheet_metal"],
            false
        );
    }
    model["steps"][5]["input"]["layout"]["spacing"]["distances_mm"] = json!([12, 8, 18]);
    rejected(&mut c, model["steps"].clone(), "strictly increase");
}
#[test]
#[ignore = "Requires Inventor 2023 catalog"]
fn punch_contract() {
    let root = std::env::var("INVENTOR_TEST_CATALOG")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Catalog".into());
    let path = std::path::Path::new(&root).join(r"Punches\curved slot.ide");
    let mut c = Client::new();
    let p = json!({"document_id":"existing","steps":[{"op":"sheet_feature","input":{"name":"Slots","feature":{"kind":"punch","sketch":"Centers","points":[1,2],"tool":{"name":"Slots","path":path,"bindings":[]}}}}]});
    assert_eq!(c.ok("validate_model", p)["requires_sheet_metal"], true);
}

#[test]
#[ignore = "Requires Apprentice and the Inventor 2023 Web assembly example"]
fn saved_assembly() {
    use base64::{Engine, engine::general_purpose::STANDARD};
    use calamine::{Reader, Xlsx, open_workbook};
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    let files = [
        "scissors1.iam",
        "blade_main-1.ipt",
        "blade_top-1.ipt",
        "scissor_spring-1.ipt",
    ]
    .map(|file| std::path::Path::new(&root).join(file));
    let original = files.each_ref().map(|file| std::fs::read(file).unwrap());
    let source = json!({"path":files[0]});
    let dir = tempfile::tempdir().unwrap();
    let mut c = Client::with_keys(Some(dir.path()));
    let tree = c.ok("assembly_tree", json!({"source":source}));
    assert_eq!(tree["total"], 3, "{tree}");
    assert_eq!(tree["bom_views"].as_array().unwrap().len(), 2);
    for item in tree["items"].as_array().unwrap() {
        assert_eq!(item["ipart_member"], false, "{item}");
        let rows: [[f64; 3]; 3] = serde_json::from_value(item["rotation"].clone()).unwrap();
        for i in 0..3 {
            for j in 0..3 {
                let product: f64 = (0..3).map(|k| rows[i][k] * rows[j][k]).sum();
                assert!((product - if i == j { 1. } else { 0. }).abs() < 1e-8);
            }
        }
        if item["path"][0] == "blade_top-1:1" {
            assert!((rows[0][0] - 25_f64.to_radians().cos()).abs() < 1e-8);
            assert!((rows[0][1] + 25_f64.to_radians().sin()).abs() < 1e-8);
            assert!((rows[2][2] + 1.).abs() < 1e-8);
        }
        assert_eq!(item["body_count"], 1, "{item}");
        assert_eq!(item["reference_missing"], false);
    }
    let mut cut = json!({"name":"Preview","participants":["blade_main-1:1"],"direction":[0,0,1],"x_direction":[1,0,0],
        "origin_mm":[0,0,0],"profile":{"kind":"polygon","vertices_mm":[[-50,-50],[50,-50],[50,50],[-50,50]]}});
    let preview = c.ok("assembly_cut_plan", json!({"source":source,"cut":cut}));
    assert_eq!(preview["can_apply"], false);
    assert_eq!(preview["all_targets_hit"], true, "{preview}");
    assert_eq!(
        preview["excluded_intersections"].as_array().unwrap().len(),
        2
    );
    let row = &preview["occurrences"][0];
    let positive = row["intersection_mm3"][0].as_f64().unwrap();
    let whole = row["mesh_mm3"].as_f64().unwrap();
    assert!(positive > 0. && positive < whole);
    let mut straight = cut.clone();
    straight["profile"] = json!({"kind":"sweep","loops_mm":[cut["profile"]["vertices_mm"]],"segments":[{"kind":"line","length_mm":200}]});
    let path = c.ok("assembly_cut_plan", json!({"source":source,"cut":straight}));
    assert_eq!(path["can_apply"], false);
    assert_eq!(path["all_targets_hit"], true);
    for bound in path["occurrences"][0]["intersection_mm3"]
        .as_array()
        .unwrap()
    {
        assert!((bound.as_f64().unwrap() - positive).abs() < 1e-5, "{path}");
    }
    cut["direction"] = json!([0, 0, -1]);
    let opposite = c.ok("assembly_cut_plan", json!({"source":source,"cut":cut}));
    let negative = opposite["occurrences"][0]["intersection_mm3"][1]
        .as_f64()
        .unwrap();
    assert!((positive + negative - whole).abs() < 1e-7);
    cut["profile"] = json!({"kind":"drill","centers_mm":[[100,100]],"diameter_mm":2.});
    let miss = c.ok("assembly_cut_plan", json!({"source":source,"cut":cut}));
    assert_eq!(miss["all_targets_hit"], false);
    assert_eq!(miss["missed_profiles"], json!([1]));
    assert_eq!(miss["estimated_removed_mm3"], json!([0., 0.]));
    cut["direction"] = json!([0, 0, 1]);
    cut["profile"] = json!({"kind":"contours","loops_mm":[
      [[-23.1,-0.1],[-22.9,-0.1],[-22.9,0.1],[-23.1,0.1]],
      [[-23.3,-0.3],[-22.7,-0.3],[-22.7,0.3],[-23.3,0.3]],
      [[61,61],[63,61],[63,62],[62,62],[62,63],[61,63]]]});
    let grouped = c.ok("assembly_cut_plan", json!({"source":source,"cut":cut}));
    assert_eq!(grouped["missed_profiles"], json!([2]));
    assert_eq!(
        grouped["region_plan"]["regions"][0]["inner_loops"],
        json!([1])
    );
    assert!(
        (grouped["estimated_removed_mm3"][0].as_f64().unwrap() - 0.32).abs() < 1e-7,
        "{grouped}"
    );
    cut["profile"] = json!({"kind":"drill","centers_mm":[[-23.,0.]],"diameter_mm":0.4});
    for (r, extra) in [
        (
            json!({"kind":"counterbore","diameter_mm":0.8,"depth_mm":0.2}),
            0.024,
        ),
        (
            json!({"kind":"spotface","diameter_mm":0.8,"depth_mm":0.2}),
            0.024,
        ),
        (
            json!({"kind":"countersink","diameter_mm":0.8,"angle_deg":90.}),
            0.032 / 3.,
        ),
    ] {
        cut["profile"]["recess"] = r;
        let plan = c.ok("assembly_cut_plan", json!({"source":source,"cut":cut}));
        assert!(plan["all_targets_hit"].as_bool().unwrap(), "{plan}");
        assert!((plan["recess_depth_mm"].as_f64().unwrap() - 0.2).abs() < 1e-8);
        for (range, scale) in [
            (&plan["estimated_removed_mm3"], 0.04 + extra),
            (&plan["occurrences"][0]["recess_extra_mm3"][0], extra),
        ] {
            let v = scale * std::f64::consts::PI;
            assert!(
                range[0].as_f64().unwrap() < v && range[1].as_f64().unwrap() > v,
                "{v} {plan}"
            );
        }
    }
    cut["origin_mm"] = json!([0., 0., -2.]);
    let missed = c.ok("assembly_cut_plan", json!({"source":source,"cut":cut}));
    assert_eq!(missed["all_targets_hit"], false);
    assert_eq!(missed["missed_profiles"], json!([]));
    assert_eq!(missed["missed_recesses"], json!([1]));
    cut["origin_mm"] = json!([0., 0., 0.]);
    cut["profile"]["tip_deg"] = json!(90.);
    cut["profile"]["minimum_floor_mm"] = json!(0.05);
    cut["depth_mm"] = json!(0.7);
    let bottom = c.ok("assembly_cut_plan", json!({"source":source,"cut":cut}));
    assert_eq!(bottom["all_targets_hit"], true);
    assert_eq!(bottom["unconfirmed_bottoms"], json!([]));
    assert_eq!(bottom["floor_requirement_met"], true);
    assert!((bottom["apex_depth_mm"].as_f64().unwrap() - 0.9).abs() < 1e-7);
    let body = &bottom["occurrences"][0];
    assert_eq!(body["bottom_contained_by_bodies"], json!([[1]]));
    let v = 0.008 * std::f64::consts::PI / 3.;
    let interval = &body["tip_mm3"][0];
    assert!(interval[0].as_f64().unwrap() < v && v < interval[1].as_f64().unwrap());
    cut["depth_mm"] = json!(0.9);
    let pierced = c.ok("assembly_cut_plan", json!({"source":source,"cut":cut}));
    assert_eq!(pierced["unconfirmed_bottoms"], json!([1]));
    assert_eq!(pierced["floor_requirement_met"], false);
    let interval = &pierced["occurrences"][0]["tip_mm3"][0];
    assert!(interval[0].as_f64().unwrap() < v * 0.875 && v * 0.875 < interval[1].as_f64().unwrap());
    let faces = c.ok(
        "assembly_cut_faces",
        json!({"source":source,"occurrence":"blade_main-1:1","body":1}),
    );
    assert_eq!(faces["total"], 37);
    assert_eq!(faces["items"][4]["eligible"], true);
    let mut grid = json!({"name":"Seed","participants":["blade_main-1:1"],"origin_mm":[-23.,0.,0.],"direction":[0,0,1],"x_direction":[1,0,0],
        "profile":{"kind":"drill","diameter_mm":0.1,"centers_mm":[[-0.21,-0.1]]},
        "pattern":{"name":"Grid","layout":{"kind":"rectangular","columns":3,"rows":2,"column_spacing_mm":0.21,"row_spacing_mm":0.2},"suppress":[5]}});
    let expanded = c.ok("assembly_cut_plan", json!({"source":source,"cut":grid}));
    assert_eq!(expanded["all_targets_hit"], true, "{expanded}");
    assert_eq!(
        expanded["pattern"]["seed_participants"],
        grid["participants"]
    );
    assert_eq!(
        expanded["pattern"]["copy_participants"],
        grid["participants"]
    );
    let element = &expanded["pattern"]["estimated_removed_by_element_mm3"];
    assert_eq!(element[4], Value::Null);
    let per = 0.05_f64.powi(2) * std::f64::consts::PI;
    for id in [0, 1, 2, 3, 5] {
        assert!(element[id][0].as_f64().unwrap() < per && element[id][1].as_f64().unwrap() > per);
    }
    let total = &expanded["estimated_removed_mm3"];
    assert!(total[0].as_f64().unwrap() < 5. * per && total[1].as_f64().unwrap() > 5. * per);
    grid["pattern"] =
        json!({"name":"Pair","layout":{"kind":"mirror","point_mm":[0.,20.],"axis_angle_deg":0.}});
    let outside = c.ok("assembly_cut_plan", json!({"source":source,"cut":grid}));
    assert_eq!(outside["missed_profiles"], json!([2]));
    assert_eq!(outside["all_targets_hit"], false);
    let mut limited = json!({"name":"Terminate","participants":["blade_main-1:1"],"origin_mm":[0.,0.,0.],
        "direction":[0.,0.,1.],"x_direction":[1.,0.,0.],
        "profile":{"kind":"drill","diameter_mm":0.4,"centers_mm":[[-23.,0.]]},
        "to_face":{"occurrence":"blade_main-1:1","body":1,"face":5,"geometry_version":faces["geometry_version"]}});
    let reference = c.ok("assembly_cut_plan", json!({"source":source,"cut":limited}));
    assert_eq!(
        reference["termination"]["within_boundary"], true,
        "{reference}"
    );
    assert_eq!(reference["termination"]["extension_enabled"], false);
    let exact = 0.04 * std::f64::consts::PI;
    let interval = &reference["estimated_removed_mm3"];
    assert!(interval[0].as_f64().unwrap() < exact && exact < interval[1].as_f64().unwrap());
    limited["origin_mm"] = json!([0., 0., -0.5]);
    limited["to_face"]["face"] = json!(3);
    limited["profile"] =
        json!({"kind":"polygon","vertices_mm":[[-23.2,-0.2],[-22.8,-0.2],[-22.8,0.2],[-23.2,0.2]]});
    let outside = c.ok("assembly_cut_plan", json!({"source":source,"cut":limited}));
    assert_eq!(outside["termination"]["outside_profiles"], json!([1]));
    assert_eq!(outside["termination"]["within_boundary"], false);
    assert_eq!(outside["extent_valid"], false);
    limited["to_face"]["extend"] = json!(true);
    let extended = c.ok("assembly_cut_plan", json!({"source":source,"cut":limited}));
    assert!((extended["estimated_removed_mm3"][0].as_f64().unwrap() - 0.08).abs() < 1e-7);
    assert_eq!(extended["termination"]["extension_enabled"], true);
    assert_eq!(extended["extent_valid"], true);
    for key in ["depth", "stale", "parallel", "behind", "not_planar"] {
        let mut bad = limited.clone();
        match key {
            "depth" => bad["depth_mm"] = json!(2.),
            "stale" => bad["to_face"]["geometry_version"] = json!("stale"),
            "parallel" => bad["to_face"]["face"] = json!(7),
            "behind" => bad["to_face"]["face"] = json!(22),
            _ => bad["to_face"]["face"] = json!(1),
        }
        assert_eq!(
            c.call("assembly_cut_plan", json!({"source":source,"cut":bad}))["result"]["isError"],
            true,
            "{key}"
        );
    }
    cut["participants"] = json!(["unknown:1"]);
    assert_eq!(
        c.call("assembly_cut_plan", json!({"source":source,"cut":cut}))["result"]["isError"],
        true
    );
    for view in ["model", "structured"] {
        let rows = c.ok("read_bom", json!({"source":source,"view":view}));
        assert_eq!(rows["total"], 3);
        let saved = c.ok("save_bom", json!({"source":source,"view":view}));
        assert_eq!(saved["view_settings_changed"], false);
        let mut file: Xlsx<_> = open_workbook(saved["file"].as_str().unwrap()).unwrap();
        let range = file.worksheet_range("BOM").unwrap();
        assert_eq!(range.height(), 4);
        for i in 0..3 {
            assert_eq!(
                range[(i + 1, 3)].to_string(),
                rows["rows"][i]["part_number"].as_str().unwrap()
            );
            assert_eq!(range[(i + 1, 5)].to_string(), "1");
        }
    }
    assert_eq!(
        c.call("read_bom", json!({"source":source,"view":"parts_only"}))["result"]["isError"],
        true
    );
    let full = json!({"kind":"assembly","view":{"source":source,"size":320}});
    let spread = json!({"kind":"assembly","view":{"source":source,"size":320,"explode":0.4}});
    let diff = c.ok("visual_compare", json!({"before":full,"after":spread}));
    assert_eq!(diff["pass"], false);
    assert_eq!(diff["after"]["source"]["legend"]["parts"], 3);
    for single in [false, true] {
        let mut args = json!({"source":source,"size":320,"explode":0.4});
        if single {
            args["only"] = json!([tree["items"][0]["path"]]);
        }
        let result = c.call("render_assembly", args);
        assert_ne!(result["result"]["isError"], true, "{result}");
        let info: Value =
            serde_json::from_str(result["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
        assert_eq!(info["parts"], if single { 1 } else { 3 });
        let data = STANDARD
            .decode(result["result"]["content"][1]["data"].as_str().unwrap())
            .unwrap();
        assert!(data.starts_with(b"\x89PNG"));
        assert!(data.len() > 1000);
    }
    for (path, bytes) in files.iter().zip(original) {
        assert_eq!(std::fs::read(path).unwrap(), bytes);
    }
}

#[test]
#[ignore = "Autodesk my_part1.ipt edge order in 2023 Web samples"]
fn connected_edge_lengths() {
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    let path = std::path::Path::new(&root).join("my_part1.ipt");
    let mut c = Client::new();
    for chain in [[1, 4, 3, 2], [1, 9, 10, 11]] {
        let mut args = json!({"source":{"path":path},"target":{"body":1},"edges":chain,"spacing":{"kind":"fit_path","count":4}});
        let r = c.ok("curve_stations", args.clone());
        assert_eq!(r["closed"], true);
        assert!((r["length_mm"].as_f64().unwrap() - 203.2).abs() < 1e-6);
        for (i, id) in chain.iter().enumerate() {
            assert_eq!(r["stations"][i]["edge"], *id);
        }
        args["spacing"] = json!({"kind":"stations","distances_mm":[10,70,80.5,173]});
        let nonuniform = c.ok("curve_stations", args.clone());
        assert_eq!(nonuniform["stations"][4]["edge"], chain[3]);
        args["edges"] = json!([chain[0], chain[2]]);
        assert_eq!(c.call("curve_stations", args)["result"]["isError"], true);
    }
}

#[test]
fn drawing_layout() {
    let mut c = Client::new();
    let mut args = json!({"sheet_mm":[420,297],"model_mm":[100,60,30],"first_angle":false});
    for first in [false, true] {
        args["first_angle"] = json!(first);
        let layout = c.ok("drawing_plan", args.clone());
        assert_eq!(layout["scale"], 1.);
        let v = layout["views"].as_array().unwrap();
        assert_eq!(v.len(), 4);
        let coord = |i: usize, j: usize| v[i]["center_mm"][j].as_f64().unwrap();
        assert_eq!(coord(0, 0), coord(1, 0));
        assert_eq!(coord(0, 1), coord(2, 1));
        assert_eq!(coord(1, 1) < coord(0, 1), first);
        assert_eq!(coord(2, 0) < coord(0, 0), first);
        for (i, b) in v.iter().enumerate() {
            for q in &v[..i] {
                assert!((0..2).any(|j| {
                    let d = |r: &Value, k: &str| r["bounds_mm"][k][j].as_f64().unwrap();
                    d(q, "max") + 17.999 <= d(b, "min") || d(b, "max") + 17.999 <= d(q, "min")
                }));
            }
        }
    }
    args["settings"] = json!({"front_plane":"xz","scales":[0.5,2,1],"iso":false,"keep_out":[{"min":[0,0],"max":[200,297]}]});
    let plan = c.ok("drawing_plan", args.clone());
    assert_eq!(plan["scale"], 1.);
    let views = plan["views"].as_array().unwrap();
    assert_eq!(views.len(), 3);
    let front = &views[0]["bounds_mm"];
    assert_eq!(
        front["max"][1].as_f64().unwrap() - front["min"][1].as_f64().unwrap(),
        30.
    );
    assert!(
        views
            .iter()
            .all(|v| v["bounds_mm"]["min"][0].as_f64().unwrap() >= 209.)
    );
    for invalid in [
        json!({"scales":[5]}),
        json!({"keep_out":[{"min":[0,0],"max":[420,297]}]}),
        json!({"gap_mm":-1}),
        json!({"scales":[]}),
    ] {
        args["settings"] = invalid;
        assert_eq!(
            c.call("drawing_plan", args.clone())["result"]["isError"],
            true
        );
    }
    args["settings"] = json!({});
    args["template_path"] = json!("unused.idw");
    assert_eq!(c.call("drawing_plan", args)["result"]["isError"], true);
}
#[test]
#[ignore = "Requires Apprentice, ISO drawing templates and Web examples"]
fn saved_drawing_layout() {
    let mut c = Client::new();
    let templates = std::env::var("INVENTOR_TEST_TEMPLATES").unwrap_or_else(|_| {
        r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Templates\en-US\Metric".into()
    });
    let web = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    for file in ["ISO.idw", "ISO.dwg"] {
        let template = std::path::Path::new(&templates).join(file);
        let original = std::fs::read(&template).unwrap();
        for sample in ["my_part1.ipt", "scissors1.iam"] {
            let model = std::path::Path::new(&web).join(sample);
            let before = std::fs::read(&model).unwrap();
            let plan = c.ok(
                "drawing_plan",
                json!({"template_path":template,"model_path":model,"first_angle":true}),
            );
            for (i, dimension) in [420., 297.].into_iter().enumerate() {
                assert!(
                    (plan["sheet_mm"][i].as_f64().unwrap() - dimension).abs() < 1e-6,
                    "{plan}"
                );
            }
            for i in 0..3 {
                let size = plan["model_mm"][i].as_f64().unwrap();
                assert!(
                    size > 0. && (sample.ends_with(".iam") || (size - 50.8).abs() < 1e-5),
                    "{plan}"
                );
            }
            assert_eq!(plan["views"].as_array().unwrap().len(), 4);
            assert!(std::fs::read(&model).unwrap() == before);
        }
        assert!(std::fs::read(&template).unwrap() == original);
    }
}
#[test]
#[ignore = "Requires a clean licensed Inventor 2023 session with a metric template"]
fn live_drafting() {
    clean_session();
    scenario_drafting();
}
fn scenario_drafting() {
    let mut c = Client::new();
    let r = c.ok(
        "plate",
        json!({"length_mm":80,"width_mm":50,"thickness_mm":10}),
    );
    let saved = c.ok(
        "export",
        json!({"document_id":r["document"]["document_id"],"name":"McpDimensions","format":"ipt"}),
    );
    let model = &saved["document"]["document_id"];
    let drawing = c.ok("new_drawing", json!({}));
    let did = &drawing["document_id"];
    let sheets = c.ok("sheets", json!({"document_id":did}));
    let sheet = &sheets["active"];
    let mut layout = json!({"document_id":did,"model_id":model,"sheet":sheet,"preview":true,"settings":{"scales":[0.5]}});
    let preview = c.ok("layout_views", layout.clone());
    assert_eq!(preview["committed"], false);
    layout["preview"] = json!(false);
    let views = c.ok("layout_views", layout);
    assert_eq!(views["result"]["actual"].as_array().unwrap().len(), 4);
    assert_eq!(views["result"]["plan"], preview["plan"]);
    assert_eq!(
        views["document"]["document_id"], *did,
        "Adding views renamed the same unsaved drawing"
    );
    assert_eq!(c.ok("inspect", json!({}))["document_id"], *did);
    let mut retrieve = json!({"document_id":did,"sheet":sheet,"views":[1,2,3],"preview":true});
    let counts = c.ok("retrieve_dimensions", retrieve.clone());
    assert_eq!(counts["retrieved"], 0);
    assert!(
        counts["views"]
            .as_array()
            .unwrap()
            .iter()
            .any(|v| v["available"].as_i64().unwrap() > 0)
    );
    retrieve["preview"] = json!(false);
    let adds = c.ok("retrieve_dimensions", retrieve);
    assert!(adds["result"]["retrieved"].as_i64().unwrap() > 0);
    let query = json!({"document_id":did,"sheet":sheet});
    let dims = c.ok("drawing_dimensions", query.clone());
    let linear = dims["items"]
        .as_array()
        .unwrap()
        .iter()
        .find(|r| r["type"] == 117474560 && r["attached"] == true && r["overridden"] == false)
        .unwrap();
    let mut edit = json!({"document_id":did,"sheet":sheet,"changes":[{"index":linear["index"],"expected_type":linear["type"],"expected_model_value":-1,"precision":4,"tolerance_precision":4,"tolerance":{"kind":"symmetric","plus_minus":0.1}}]});
    assert_eq!(
        c.call("dimension_tolerances", edit.clone())["result"]["isError"],
        true
    );
    edit["changes"][0]["expected_model_value"] = linear["model_value"].clone();
    let result = c.ok("dimension_tolerances", edit);
    assert_eq!(result["result"]["changes"][0]["tolerance_type"], 31235);
    let after = c.ok("drawing_dimensions", query);
    let checked = &after["items"][linear["index"].as_u64().unwrap() as usize - 1];
    assert_eq!(checked["tolerance_type"], 31235);
    assert_eq!(checked["precision"], 4);
    assert_eq!(checked["tolerance_precision"], 4);
    assert!((checked["upper"].as_f64().unwrap() - 0.1).abs() < 1e-6);
    assert_eq!(checked["model_value"], linear["model_value"]);
    let files = c.ok(
        "batch_export",
        json!({"document_id":did,"name":"McpDimensions","formats":["idw","pdf","png"]}),
    );
    check_outputs(&files, &["idw", "pdf", "png"]);
    let stored = &files["outputs"][0]["document"]["document_id"];
    assert_ne!(stored, did, "SaveAs must invalidate the unsaved drawing id");
    assert_eq!(
        c.call("sheets", json!({"document_id":did}))["result"]["isError"],
        true
    );
    let current = c.ok(
        "drawing_dimensions",
        json!({"document_id":stored,"sheet":sheet}),
    );
    let row = &current["items"][linear["index"].as_u64().unwrap() as usize - 1];
    assert_eq!(row["tolerance_type"], 31235);
    assert_eq!(row["precision"], 4);
    assert_eq!(row["tolerance_precision"], 4);
    assert!((row["upper"].as_f64().unwrap() - 0.1).abs() < 1e-6);
}

fn web_source(name: &str) -> Value {
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    json!({"path":std::path::Path::new(&root).join(name)})
}
#[test]
#[ignore = "Requires 2023 Apprentice and installed sample IPTs"]
fn volume_differences() {
    let mut c = Client::new();
    let mut compare = |a: &str, b: &str| {
        let r = c.ok(
            "volume_difference",
            json!({"before":web_source(a),"after":web_source(b),"before_body":1,"after_body":1}),
        );
        eprintln!("{a} vs {b} {r}");
        let v = |k: &str| r[k].as_f64().unwrap();
        assert!((v("before_mm3") - v("removed_mm3") - v("common_mm3")).abs() < 1e-6);
        assert!((v("after_mm3") - v("added_mm3") - v("common_mm3")).abs() < 1e-6);
        if a == b {
            assert!(v("symmetric_difference_mm3").abs() < 1e-5);
        }
        r
    };
    let cube = "my_part1.ipt";
    let gear = "bevel_gear-1.ipt";
    let spring = "scissor_spring-1.ipt";
    assert!((compare(cube, cube)["common_mm3"].as_f64().unwrap() - 131096.512).abs() < 1e-6);
    for f in [gear, spring] {
        compare(f, f);
        let r = compare(cube, f);
        let reverse = compare(f, cube);
        let overlap = r["common_mm3"].as_f64().unwrap();
        if f == gear {
            assert!(overlap.abs() < 1e-6);
        } else {
            assert!((overlap - r["after_mm3"].as_f64().unwrap()).abs() < 1e-6);
            assert!((overlap - 15.0030921138).abs() < 1e-5);
        }
        assert!(
            (r["removed_mm3"].as_f64().unwrap() - reverse["added_mm3"].as_f64().unwrap()).abs()
                < 1e-5
        );
    }
    let bad=c.call("volume_difference",json!({"before":{"path":web_source(gear)["path"],"geometry_version":"stale"},"after":web_source(cube),"before_body":1,"after_body":1}));
    assert_eq!(bad["result"]["isError"], true);
}

// Evaluate the control polygon independently using homogeneous de Boor recursion.
fn spline_at(curve: &Value, x: f64) -> [f64; 3] {
    let d = curve["order"].as_u64().unwrap() as usize - 1;
    let knots = curve["knots"]
        .as_array()
        .unwrap()
        .iter()
        .map(|k| k.as_f64().unwrap())
        .collect::<Vec<_>>();
    let poles = curve["poles_mm"].as_array().unwrap();
    assert_eq!(knots.len(), poles.len() + d + 1);
    let span = (knots.partition_point(|u| *u <= x) - 1).min(poles.len() - 1);
    let mut p = (span - d..=span)
        .map(|i| {
            let w = curve["weights"][i].as_f64().unwrap_or(1.);
            let point = |j: usize| poles[i][j].as_f64().unwrap() * w;
            [point(0), point(1), point(2), w]
        })
        .collect::<Vec<_>>();
    for r in 1..=d {
        for j in (r..=d).rev() {
            let i = span - d + j;
            let a = (x - knots[i]) / (knots[i + d + 1 - r] - knots[i]);
            p[j] = std::array::from_fn(|k| (1. - a) * p[j - 1][k] + a * p[j][k]);
        }
    }
    std::array::from_fn(|k| p[d][k] / p[d][3])
}
#[test]
#[ignore = "Requires 2023 Apprentice and installed sample IPTs"]
fn precise_edge_data() {
    let mut c = Client::new();
    for (file, index, kind) in [
        ("my_part1.ipt", 1, "line"),
        ("bevel_gear-1.ipt", 1, "circle"),
        ("bevel_gear-1.ipt", 7, "bspline"),
        ("blade_main-1.ipt", 5, "arc"),
        ("blade_top-1.ipt", 4, "bspline"),
        ("blade_main-1.ipt", 50, "bspline"),
        ("blade_top-1.ipt", 21, "elliptical_arc"),
    ] {
        let r = c.ok(
            "edge_curve",
            json!({"source":web_source(file),"body":1,"edge":index}),
        );
        let g = &r["curve"];
        assert_eq!(g["kind"], kind);
        let length = r["length_mm"].as_f64().unwrap();
        assert!(length > 0.);
        if kind == "circle" || kind == "arc" {
            let sweep = g["sweep_deg"].as_f64().unwrap_or(360.).to_radians().abs();
            assert!((sweep * g["radius_mm"].as_f64().unwrap() - length).abs() < 1e-5);
        }
        if kind == "bspline" {
            assert_eq!(g["weights"].is_array(), file == "bevel_gear-1.ipt");
            let range = &g["parameters_start_end"];
            let (a, b) = (range[0].as_f64().unwrap(), range[1].as_f64().unwrap());
            if file == "blade_main-1.ipt" {
                assert!(a > b);
                assert!((r["start_mm"][0].as_f64().unwrap() + 5.527961142635).abs() < 1e-7);
            }
            for (t, key) in [
                (a, "start_mm"),
                ((a + b) / 2., "mid_parameter_mm"),
                (b, "end_mm"),
            ] {
                for (i, x) in spline_at(g, t).iter().enumerate() {
                    assert!(
                        (x - r[key][i].as_f64().unwrap()).abs() < 1e-5,
                        "{file} {key} {x} {r}"
                    );
                }
            }
        }
    }
}

#[test]
fn revision_contract() {
    let mut c = Client::new();
    let step = |definition: Value| json!({"op":"revise_feature","input":{"feature":"Seed","definition":definition}});
    let job = |def| json!({"document_id":"existing","steps":[step(def)]});
    for d in [
        json!({"kind":"coil","pitch_mm":5,"turns":8,"taper_deg":2,"reverse":true}),
        json!({"kind":"coil","pitch_mm":7,"height_mm":21}),
        json!({"kind":"coil","pitch_mm":2,"turns":6,"spiral":true}),
        json!({"kind":"hole","extent":{"kind":"blind","depth_mm":10,"tip_deg":118,"direction":"negative"},"recess":{"kind":"counterbore","diameter_mm":8,"depth_mm":3}}),
        json!({"kind":"hole","extent":{"kind":"through","direction":"positive"},"remove_recess":true}),
        json!({"kind":"hole","extent":{"kind":"to_face","body":1,"face":2},"recess":{"kind":"countersink","diameter_mm":8,"angle_deg":90}}),
        json!({"kind":"shell","side":"outside"}),
        json!({"kind":"thicken","direction":"symmetric"}),
        json!({"kind":"revolution_axis","axis":"Y"}),
        json!({"kind":"sweep","path":"P","sketch":"Profile","copy_as":"NewSweep"}),
        json!({"kind":"loft","sections":["A","B"],"copy_as":"NewLoft"}),
        json!({"kind":"loft","merge_tangent_faces":true}),
    ] {
        assert_eq!(c.ok("validate_model", job(d))["valid"], true);
    }
    for d in [
        json!({"kind":"hole","recess":{"kind":"countersink","diameter_mm":8,"angle_deg":180}}),
        json!({"kind":"hole","remove_recess":true,"recess":{"kind":"spotface","diameter_mm":9,"depth_mm":1}}),
        json!({"kind":"coil","turns":10}),
        json!({"kind":"coil","turns":10,"pitch_mm":5,"height_mm":100}),
        json!({"kind":"sweep","path":"P","copy_as":"Copy"}),
        json!({"kind":"loft","sections":["A","a"]}),
        json!({"kind":"loft","sections":["A","B"],"closed":true}),
        json!({"kind":"loft","sections":["A","B"],"copy_as":"seed"}),
    ] {
        assert_eq!(c.call("validate_model", job(d))["result"]["isError"], true);
    }
    rejected(
        &mut c,
        json!([step(json!({"kind":"shell","side":"inside"}))]),
        "Unknown feature",
    );
}

#[test]
fn invalid_slice_inputs() {
    let mut c = Client::new();
    let plan: Value = serde_json::from_str(include_str!("../examples/curve_slices.json")).unwrap();
    for (field, value) in [
        ("order", json!(1)),
        ("order", json!(7)),
        ("knots", json!([0, 0, 1, 1, 1, 1])),
        ("knots", json!([0, 0, 0, 1, 0, 1])),
        ("weights", json!([1, 1])),
        ("weights", json!([1, -1, 1])),
    ] {
        let mut p = plan.clone();
        p["steps"][0]["input"]["entities"][0][field] = value;
        assert_eq!(c.call("validate_model", p)["result"]["isError"], true);
    }
    for (field, value) in [
        ("cuts", json!([])),
        ("cuts", json!([0.2, 0.2])),
        ("cuts", json!([0, 0.5])),
        ("cuts", json!([1])),
        ("keep", json!([2, 2])),
        ("keep", json!([4])),
    ] {
        let mut p = plan.clone();
        p["steps"][1]["input"]["edit"][field] = value;
        assert_eq!(c.call("validate_model", p)["result"]["isError"], true);
    }
}
#[test]
#[ignore = "Requires Inventor 2023 Apprentice transient geometry"]
fn native_curve_pieces() {
    let mut c = Client::new();
    let plan: Value = serde_json::from_str(include_str!("../examples/curve_slices.json")).unwrap();
    let entities = &plan["steps"][0]["input"]["entities"];
    let near = |actual: &Value, expected: f64| {
        assert!(
            (actual.as_f64().unwrap() - expected).abs() < 1e-5,
            "{actual} differs from {expected}"
        )
    };
    let cuts = json!([0.25, 0.75]);
    let quarter = c.ok(
        "curve_plan",
        json!({"curve":entities[0],"cuts":cuts,"keep":[2]}),
    );
    near(&quarter["length_mm"], 5. * std::f64::consts::PI);
    near(&quarter["kept_length_mm"], 2.5 * std::f64::consts::PI);
    let segment = &quarter["segments"][0];
    assert_eq!(segment["piece"], 2);
    for (k, theta) in [
        ("start_mm", 22.5f64),
        ("mid_length_mm", 45.),
        ("end_mm", 67.5),
    ] {
        near(&segment[k][0], 10. * theta.to_radians().cos());
        near(&segment[k][1], 10. * theta.to_radians().sin());
    }
    let oval = c.ok("curve_plan", json!({"curve":entities[1],"cuts":cuts}));
    let full = oval["length_mm"].as_f64().unwrap();
    near(&oval["kept_length_mm"], full);
    near(&oval["segments"][1]["length_mm"], full / 2.);
    let e=c.ok("curve_plan",json!({"curve":{"kind":"elliptical_arc","center":[0,0],"major_radius_mm":17,"minor_radius_mm":9,"rotation_deg":0,"start_deg":0,"sweep_deg":180},"cuts":[0.5]}));
    near(&e["length_mm"], full / 2.);
    near(&e["segments"][0]["end_mm"][1], 9.);
    for y in [-10., 10.] {
        let mut arc = entities[2].clone();
        arc["mid"][1] = json!(y);
        let a = c.ok("curve_plan", json!({"curve":arc,"cuts":[0.5]}));
        near(&a["segments"][0]["start_mm"][0], 80.);
        near(&a["segments"][1]["end_mm"][0], 100.);
        near(&a["segments"][1]["start_mm"][1], y);
        near(&a["length_mm"], 10. * std::f64::consts::PI);
    }
    let clockwise=c.ok("curve_plan",json!({"curve":{"kind":"elliptical_arc","center":[0,0],"major_radius_mm":17,"minor_radius_mm":9,"rotation_deg":0,"start_deg":90,"sweep_deg":-180},"cuts":[0.5]}));
    near(&clockwise["segments"][0]["start_mm"][1], 9.);
    near(&clockwise["segments"][0]["end_mm"][0], 17.);
    near(&clockwise["segments"][1]["end_mm"][1], -9.);
    let plain=c.ok("curve_plan",json!({"curve":{"kind":"nurbs","order":2,"poles_mm":[[0,0],[3,4]],"knots":[0,0,1,1]},"cuts":[0.25]}));
    near(&plain["segments"][0]["length_mm"], 1.25);
}

#[test]
#[ignore = "Requires 2023 Apprentice and Web sample models"]
fn rolling_ball_clearance() {
    let mut c = Client::new();
    let source = web_source("my_part1.ipt");
    let mut request = json!({"source":source,"body":1,"edges":[1],"radius_mm":5.});
    assert!(
        c.ok("fillet_screen", request.clone())
            .get("clearance")
            .is_none()
    );
    request["check_clearance"] = json!(true);
    for (r, hit) in [(5., false), (25.4, false), (35., true)] {
        request["radius_mm"] = json!(r);
        let report = c.ok("fillet_screen", request.clone());
        let check = &report["clearance"];
        assert_eq!(check["complete"], true, "{report}");
        assert_eq!(check["body_faces"], 6);
        assert_eq!(
            check["intrusion_edges"],
            if hit { json!([1]) } else { json!([]) }
        );
        let samples = check["edges"][0]["cases"][0]["samples"].as_array().unwrap();
        assert_eq!(samples.len(), 7);
        for q in samples {
            let f = q["fraction"].as_f64().unwrap();
            let expected = (50.8_f64 - r).min(f.min(1. - f) * 50.8);
            assert!(
                (q["nearest_other"]["distance_mm"].as_f64().unwrap() - expected).abs() < 1e-5,
                "{q}"
            );
            assert!(
                (q["nearest_remote"]["distance_mm"].as_f64().unwrap() - (50.8 - r)).abs() < 1e-5
            );
            if f == 0. || f == 1. {
                assert_eq!(q["inside_end_faces"].as_array().unwrap().len(), 1);
            }
            for support in q["support_witnesses"].as_array().unwrap() {
                assert!(support["gap_mm"].as_f64().unwrap().abs() < 1e-5, "{q}");
            }
        }
    }
}
#[test]
#[ignore = "Requires 2023 Apprentice and Web sample models"]
fn planar_fillet_bounds() {
    let mut c = Client::new();
    let mut request =
        json!({"source":web_source("my_part1.ipt"),"body":1,"edges":[1],"radius_mm":35.});
    let one = c.ok("fillet_screen", request.clone());
    assert_eq!(one["screen_complete"], true, "{one}");
    assert!((one["group_limit_mm"].as_f64().unwrap() - 50.8).abs() < 1e-6);
    assert_eq!(one["conflicting_edges"], json!([]));
    request["edges"] = json!((1..=12).collect::<Vec<_>>());
    let all = c.ok("fillet_screen", request.clone());
    assert_eq!(all["screen_complete"], true, "{all}");
    assert!((all["group_limit_mm"].as_f64().unwrap() - 25.4).abs() < 1e-6);
    assert_eq!(all["conflicting_edges"].as_array().unwrap().len(), 12);
    for edge in all["analyzed"].as_array().unwrap() {
        assert!((edge["normal_angle_deg"].as_f64().unwrap() - 90.).abs() < 1e-6);
        for s in edge["supports"].as_array().unwrap() {
            assert!((s["remaining_mm"].as_f64().unwrap() + 19.2).abs() < 1e-6);
        }
    }
    request["radius_mm"] = json!(5.);
    assert_eq!(
        c.ok("fillet_screen", request.clone())["conflicting_edges"],
        json!([])
    );
    request["source"] = web_source("bevel_gear-1.ipt");
    request["edges"] = json!([7]);
    let curved = c.ok("fillet_screen", request.clone());
    assert_eq!(curved["screen_complete"], false);
    assert!(curved["group_limit_mm"].is_null());
    assert_eq!(curved["unresolved"][0]["edge"], 7);
    request["edges"] = json!([1, 1]);
    assert_eq!(c.call("fillet_screen", request)["result"]["isError"], true);
}

#[test]
#[ignore = "Requires Inventor 2023 Apprentice Web sample parts"]
fn tapered_support_limits() {
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    let mut c = Client::new();
    let k = 2f64.sqrt() - 1.;
    let slant = 0.1 * 2f64.sqrt();
    let near = |v: &Value, x: f64| assert!((v.as_f64().unwrap() - x).abs() < 1e-6, "{v} vs {x}");
    for (file, end) in [("blade_main-1.ipt", 15), ("blade_top-1.ipt", 17)] {
        let source = json!({"path":std::path::Path::new(&root).join(file)});
        for (a, b) in [(1, 2), (end, 3)] {
            let result = c.ok(
                "fillet_screen",
                json!({"source":source,"body":1,"edges":[a,b],"radius_mm":0.18}),
            );
            assert_eq!(result["screen_complete"], true, "{result}");
            near(&result["group_limit_mm"], slant / (2. * k));
            assert_eq!(result["conflicting_edges"].as_array().unwrap().len(), 2);
            for edge in result["analyzed"].as_array().unwrap() {
                let plane = edge["edge"] == a;
                near(&edge["normal_angle_deg"], 45.);
                near(&edge["setback_mm"], 0.18 * k);
                let sides = edge["supports"].as_array().unwrap();
                let cone = sides
                    .iter()
                    .find(|s| s["support_kind"] == "conical_wall")
                    .unwrap();
                near(&cone["width_mm"], slant);
                near(&cone["axial_width_mm"], 0.1);
                near(&cone["signed_taper_deg"], if plane { -45. } else { 45. });
                assert_eq!(cone["wall_inward"], true);
                assert_eq!(
                    cone["first_peer_contact"]["edge"],
                    if plane { b } else { a }
                );
                near(
                    &cone["tangent_ring"]["radius_mm"],
                    if plane {
                        1.55 - 0.18 * k / 2f64.sqrt()
                    } else {
                        1.45 + 0.18 * k / 2f64.sqrt()
                    },
                );
            }
            let blend = json!({"name":"Taper","body":1,"chain":false,"shape":{"kind":"round","groups":[
                {"kind":"constant","edges":[a],"radius_mm":0.15},{"kind":"constant","edges":[b],"radius_mm":0.05}]}});
            let screen = c.ok("blend_screen", json!({"source":source,"blend":blend}));
            assert_eq!(screen["unsupported_strips"], json!([]));
            assert_eq!(screen["support_risk_edges"], json!([]));
            for edge in screen["edges"].as_array().unwrap() {
                let cone = edge["supports"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .find(|s| s["support_kind"] == "conical_wall")
                    .unwrap();
                near(&cone["control_scale_limits"][0], slant / (0.2 * k));
                near(&cone["clearance_range_mm"][0], slant - 0.2 * k);
            }
        }
    }
}

#[test]
#[ignore = "Requires 2023 Apprentice and nested IPT fixtures"]
fn shoulder_material_side() {
    let Some(root) = std::env::var_os("INVENTOR_TEST_NESTED") else {
        return;
    };
    let file = std::path::Path::new(&root).join("3d_printer_part/x-end-idler.ipt");
    if !file.is_file() {
        return;
    }
    let mut c = Client::new();
    let source = json!({"path":file});
    let page = c.ok(
        "file_geometry",
        json!({"path":file,"body":1,"selection":"faces","offset":16}),
    );
    let face = &page["items"][0];
    assert_eq!(face["index"], 17);
    assert!((face["normal"][1].as_f64().unwrap() - 1.).abs() < 1e-7);
    let probe = c.ok(
        "probe_face",
        json!({"source":source,"target":{"body":1},"face":17}),
    );
    assert_eq!(probe["normal"], face["normal"]);
    for y in [1, -1] {
        let pick = c.ok(
            "select_geometry",
            json!({"source":source,"body":1,"selection":"faces","normal":[0,y,0],"limit":50}),
        );
        assert_eq!(
            pick["items"]
                .as_array()
                .unwrap()
                .iter()
                .any(|v| v["index"] == 17),
            y == 1
        );
    }
    let test = c.ok(
        "fillet_screen",
        json!({"source":source,"body":1,"edges":[40,42],"radius_mm":0.65}),
    );
    assert_eq!(test["screen_complete"], true, "{test}");
    assert!((test["group_limit_mm"].as_f64().unwrap() - 0.65).abs() < 1e-6);
    for row in test["analyzed"].as_array().unwrap() {
        assert_eq!(row["supports"][0]["convex"], row["edge"] == 40);
    }
}

#[test]
#[ignore = "Requires 2023 Apprentice and nested IPT fixtures"]
fn annular_support_limits() {
    let Some(base) = std::env::var_os("INVENTOR_TEST_NESTED") else {
        return;
    };
    let root = std::path::Path::new(&base);
    let washer = root.join("standard_parts/DIN 125-1  A/DIN 125 - A 8.4.ipt");
    let holder = root.join("3d_printer_part/x-carriage-holder.ipt");
    if !washer.is_file() || !holder.is_file() {
        return;
    }
    let mut c = Client::new();
    let source = json!({"path":washer});
    let result = c.ok(
        "fillet_screen",
        json!({"source":source,"body":1,"edges":[1,2,3,4],"radius_mm":0.8}),
    );
    assert_eq!(result["screen_complete"], true, "{result}");
    assert_eq!(result["conflicting_edges"].as_array().unwrap().len(), 4);
    let near = |v: &Value, x: f64| assert!((v.as_f64().unwrap() - x).abs() < 1e-6, "{v} vs {x}");
    for edge in result["analyzed"].as_array().unwrap() {
        let sides = &edge["supports"];
        assert_eq!(sides[0]["support_kind"], "planar_ring");
        assert_eq!(sides[1]["support_kind"], "cylindrical_wall");
        near(&sides[0]["limit_mm"], 1.9);
        near(&sides[1]["limit_mm"], 0.8);
        near(&sides[0]["remaining_mm"], 2.2);
        near(&sides[1]["remaining_mm"], 0.);
    }
    let blend = json!({"name":"Mixed","body":1,"shape":{"kind":"round","groups":[{"kind":"constant","edges":[1],"radius_mm":1.2},{"kind":"constant","edges":[2],"radius_mm":0.6}]}});
    let screen = c.ok("blend_screen", json!({"source":source,"blend":blend}));
    assert_eq!(screen["unsupported_strips"], json!([]), "{screen}");
    assert_eq!(screen["support_risk_edges"].as_array().unwrap().len(), 2);
    for edge in screen["edges"].as_array().unwrap() {
        let wall = &edge["supports"][1];
        near(&wall["control_scale_limits"][0], 1.6 / 1.8);
        near(&wall["clearance_range_mm"][0], -0.2);
    }
    let pair = c.ok(
        "fillet_screen",
        json!({"source":{"path":holder},"body":1,"edges":[1,3],"radius_mm":1.25}),
    );
    assert_eq!(pair["screen_complete"], true, "{pair}");
    near(&pair["group_limit_mm"], 1.25);
    assert_eq!(pair["conflicting_edges"].as_array().unwrap().len(), 2);
}

#[test]
fn datum_dependencies() {
    let mut c = Client::new();
    let mut plan: Value =
        serde_json::from_str(include_str!("../examples/reference_frame.json")).unwrap();
    let graph = c.ok("validate_model", plan.clone());
    assert_eq!(
        graph["work_dependencies"]["axis:toolaxis"],
        json!(["point:anchor1", "plane:xz"])
    );
    assert_eq!(
        graph["work_dependencies"]["ucs:frame"],
        json!(["point:anchor0", "point:anchor2", "point:anchor1"])
    );
    let steps = plan["steps"].as_array_mut().unwrap();
    steps.push(json!({"op":"work_geometry","input":{"kind":"derived","name":"Lateral","method":"parallel_axis","refs":[{"kind":"axis","name":"PROJECTED"},{"kind":"point","name":"Anchor2"}],"redefine":true}}));
    rejected(
        &mut c,
        json!(steps),
        "axis:lateral -> axis:projected -> axis:lateral",
    );
    steps.pop();
    steps.push(json!({"op":"work_geometry","input":{"kind":"derived","name":"XY","method":"three_point_plane","refs":[{"kind":"point","name":"Anchor0"},{"kind":"point","name":"Anchor1"},{"kind":"point","name":"Anchor2"}],"redefine":true}}));
    rejected(&mut c, json!(steps), "Origin geometry");
    let mut crossing = json!({"op":"work_geometry","input":{"kind":"derived","name":"Hit","method":"curve_intersection","refs":[{"kind":"edge","body":1,"index":1},{"kind":"plane","name":"XY"}]}});
    rejected(&mut c, json!([crossing]), "near_mm");
    crossing["input"]["near_mm"] = json!([1, 2, 3]);
    let tangent = json!({"op":"work_geometry","input":{"kind":"derived","name":"Contact","method":"line_tangent_plane","refs":[{"kind":"axis","name":"Y"},{"kind":"face","body":1,"index":2}],"near_mm":[0,5,0]}});
    let mut point = json!({"op":"work_geometry","input":{"kind":"derived","name":"Tip","method":"vertex_point","refs":[{"kind":"vertex","body":1,"index":1}]}});
    let valid = c.ok("validate_model", json!({"steps":[crossing,tangent,point]}));
    assert_eq!(valid["valid"], true);
    point["input"]["refs"] = json!([{"kind":"point","name":"Hit"}]);
    rejected(&mut c, json!([crossing, point]), "requires a vertex");
}

#[test]
fn sketch_freedom() {
    let mut c = Client::new();
    let mut recipe: Value =
        serde_json::from_str(include_str!("../examples/constrained_plate.json")).unwrap();
    let net = &mut recipe["steps"][0]["input"]["network"];
    let r = c.ok("sketch_dof", net.clone());
    assert_eq!(r["degrees_of_freedom"], 7, "{r}");
    assert_eq!(r["rank"], 4);
    assert_eq!(r["mobile"][0]["point"], 3);
    assert_eq!(r["dependent_constraints"], json!([]));
    assert_eq!(r["suggestions"].as_array().unwrap().len(), 7);
    let constraints = &mut net["constraints"];
    constraints
        .as_array_mut()
        .unwrap()
        .extend(r["suggestions"].as_array().unwrap().clone());
    let solved = c.ok("sketch_dof", net.clone());
    assert_eq!(solved["degrees_of_freedom"], 0, "{solved}");
    assert_eq!(solved["mobile"], json!([]));
    assert_eq!(solved["dependent_constraints"], json!([]));
    net["constraints"]
        .as_array_mut()
        .unwrap()
        .push(json!({"kind":"parallel","lines":[1,3]}));
    let conflict = c.ok("sketch_dof", net.clone());
    assert_eq!(conflict["dependent_constraints"], json!([11]));
    rejected(&mut c, recipe["steps"].clone(), "Dependent or singular");
    for bad in [
        json!({"points_mm":[[0,0],[10,5]],"lines":[[1,2]],"constraints":[{"kind":"horizontal","line":1}]}),
        json!({"points_mm":[[0,0],[10,5]],"lines":[[1,0]]}),
        json!({"points_mm":[[0,0],[10,0],[0,5]],"arcs":[{"center":1,"start":2,"end":3}]}),
        json!({"points_mm":[[0,0],[10,0]],"constraints":[{"kind":"distance_y","points":[1,2]}]}),
        json!({"points_mm":[[0,0],[10,0]],"constraints":[{"kind":"ground","point":99}]}),
        json!({"points_mm":[[0,0]],"constraints":[{"kind":"radius","circle":0}]}),
        json!({"points_mm":[[0,0]],"constraints":[{"kind":"ground","point":1,"extra":true}]}),
    ] {
        let out = c.call("sketch_dof", bad);
        assert!(
            out["result"]["isError"] == true || out.get("error").is_some(),
            "{out}"
        );
    }
}

#[test]
fn sector_contract() {
    let mut c = Client::new();
    let mut plan: Value = serde_json::from_str(include_str!("../examples/sector.json")).unwrap();
    for degrees in [-5., 0., 280.1] {
        plan["steps"][1]["input"]["opposite_deg"] = json!(degrees);
        rejected(&mut c, plan["steps"].clone(), "Both angles");
    }
    plan["steps"][1]["input"]["opposite_deg"] = json!(280.);
    assert_eq!(c.ok("validate_model", plan.clone())["valid"], true);
    plan["steps"][1]["input"]["direction"] = json!("symmetric");
    rejected(&mut c, plan["steps"].clone(), "Choose positive");
    plan["steps"][1]["input"]["direction"] = json!("negative");
    plan["steps"][1]["input"]["operation"] = json!("intersect");
    plan["steps"][1]["input"]["affected_bodies"] = json!([1, 2]);
    assert_eq!(c.ok("validate_model", plan.clone())["valid"], true);
    let seed = plan["steps"][1].clone();
    plan["steps"][1]["input"]["name"] = json!("RingSector_Primary");
    plan["steps"].as_array_mut().unwrap().push(seed);
    rejected(&mut c, plan["steps"].clone(), "Duplicate feature");
    let edit = json!({"op":"surface","input":{"edit":{"name":"Middle","action":"mid_surface","body":1,"first":1,"second":2}}});
    assert_eq!(
        c.ok("validate_model", json!({"steps":[edit]}))["valid"],
        true
    );
}
#[test]
#[ignore = "Uses native Apprentice faces"]
fn analytic_midpoints() {
    let mut c = Client::new();
    for (a, b) in [(1, 6), (2, 4), (5, 3)] {
        let r=c.ok("mid_surface_plan",json!({"source":web_source("my_part1.ipt"),"body":1,"first":a,"second":b,"near_mm":[0,0,0]}));
        assert_eq!(r["direction"], "negative");
        assert!((r["gap_mm"].as_f64().unwrap() - 50.8).abs() < 1e-6);
        assert!(
            r["middle_point_mm"]
                .as_array()
                .unwrap()
                .iter()
                .all(|x| x.as_f64().unwrap().abs() < 1e-6)
        );
    }
    for (a, b) in [(15, 17), (17, 15)] {
        let r = c.ok(
            "mid_surface_plan",
            json!({"source":web_source("scissor_spring-1.ipt"),"body":1,"first":a,"second":b}),
        );
        assert_eq!(r["type"], "cylinder");
        assert_eq!(r["direction"], "negative", "{r}");
        assert!((r["gap_mm"].as_f64().unwrap() - 0.2).abs() < 1e-6, "{r}");
        assert!((r["middle_radius_mm"].as_f64().unwrap() - 1.4).abs() < 1e-6);
    }
    for (file, a, b) in [
        ("my_part1.ipt", 1, 2),
        ("scissor_spring-1.ipt", 14, 17),
        ("my_part1.ipt", 1, 1),
    ] {
        let r = c.call(
            "mid_surface_plan",
            json!({"source":web_source(file),"body":1,"first":a,"second":b}),
        );
        assert_eq!(r["result"]["isError"], true, "{r}");
    }
}

#[test]
#[ignore = "Uses native Apprentice keys and two temporary copies of an Autodesk sample"]
fn review_and_rebind() {
    let root = tempfile::tempdir().unwrap();
    let first = root.path().join("first.ipt");
    let second = root.path().join("second.ipt");
    let original = std::fs::read(web_source("my_part1.ipt")["path"].as_str().unwrap()).unwrap();
    for file in [&first, &second] {
        std::fs::write(file, &original).unwrap();
    }
    let client = || Client::with_keys(Some(root.path()));
    let mut c = client();
    let remember = c.ok(
        "remember_geometry",
        json!({"source":{"path":first},"body":1,"selection":"edges","indices":[1]}),
    );
    let old = &remember["items"][0]["reference"];
    assert_eq!(remember["items"][0]["can_compare"], true, "{remember}");
    let mut search =
        json!({"source":{"path":second},"reference":old,"body":1,"max_distance_mm":100});
    assert_eq!(
        c.call("reference_candidates", search.clone())["result"]["isError"],
        true
    );
    search["previous_path"] = json!(first);
    let options = c.ok("reference_candidates", search.clone());
    assert_eq!(options["relocated"], true);
    assert_eq!(options["automatic_replacement"], false);
    assert_eq!(options["total"], 4, "{options}");
    assert_eq!(options["items"][0]["native_match"], true);
    assert_eq!(options["items"][0]["index"], 1);
    let chosen = &options["items"][1];
    assert_eq!(chosen["native_match"], false);
    drop(c);
    let mut c = client();
    let mut request =
        json!({"search":search,"index":chosen["index"],"fingerprint":chosen["fingerprint"]});
    assert_eq!(
        c.call("rebind_geometry", request.clone())["result"]["isError"],
        true
    );
    request["search"]["source"]["geometry_version"] = json!("stale");
    assert_eq!(
        c.call("rebind_geometry", request.clone())["result"]["isError"],
        true
    );
    request["search"]["source"]["geometry_version"] = options["geometry_version"].clone();
    let mut wrong = request.clone();
    wrong["index"] = json!(1);
    assert_eq!(c.call("rebind_geometry", wrong)["result"]["isError"], true);
    let replacement = c.ok("rebind_geometry", request);
    assert_ne!(&replacement["reference"], old);
    assert_eq!(replacement["model_changed"], false);
    drop(c);
    let mut c = client();
    let refreshed = c.ok(
        "resolve_geometry",
        json!({"source":{"path":second},"references":[replacement["reference"]]}),
    );
    assert_eq!(refreshed["items"][0]["index"], chosen["index"]);
    let retained = c.ok(
        "resolve_geometry",
        json!({"source":{"path":first},"references":[old]}),
    );
    assert_eq!(retained["items"][0]["index"], 1);
    search["source"] = web_source("bevel_gear-1.ipt");
    assert_eq!(
        c.call("reference_candidates", search)["result"]["isError"],
        true
    );
    for file in [first, second] {
        assert_eq!(std::fs::read(file).unwrap(), original);
    }
}

#[test]
#[ignore = "Uses native Apprentice geometry"]
fn face_signature_review() {
    let dir = tempfile::tempdir().unwrap();
    let mut c = Client::with_keys(Some(dir.path()));
    let src = web_source("my_part1.ipt");
    let saved = c.ok(
        "remember_geometry",
        json!({"source":src,"body":1,"selection":"faces","indices":[1,2]}),
    );
    let mut review = json!({"source":src,"body":1,"max_distance_mm":100,"reference":saved["items"][0]["reference"]});
    let unique = c.ok("reference_candidates", review.clone());
    assert_eq!(unique["total"], 1);
    assert_eq!(unique["items"][0]["index"], 1);
    assert_eq!(unique["unreadable_count"], 0);
    review["angle_deg"] = json!(180);
    let all = c.ok("reference_candidates", review.clone());
    assert_eq!(all["total"], 6);
    review["max_distance_mm"] = json!(0.001);
    review["near_mm"] = json!([0, 0, 0]);
    assert_eq!(c.ok("reference_candidates", review.clone())["total"], 0);
    review["near_mm"] = all["items"][2]["signature"]["center_mm"].clone();
    let near = c.ok("reference_candidates", review);
    assert_eq!(near["total"], 1);
    assert_eq!(near["items"][0]["index"], all["items"][2]["index"]);
}

#[test]
fn assembly_hole_driving_distances() {
    let mut c = Client::new();
    let recipe: Value =
        serde_json::from_str(include_str!("../validation/edit/Dimensioned.json")).unwrap();
    let result = c.ok("assembly_cut_edit_plan", recipe.clone());
    assert_eq!(result["can_apply"], false);
    let centers = &result["proposed"]["definition"]["centers"];
    assert_eq!(centers[0]["position_mm"], json!([-5.0, 2.0]));
    assert_eq!(centers[0]["anchor_mm"], json!([-10.0, -10.0]));
    assert_eq!(centers[1]["position_mm"], json!([8.0, 0.0]));
    for i in 0..8 {
        let mut bad = recipe.clone();
        let change = &mut bad["change"];
        match i {
            0 => change["moves"][0]["position_mm"] = json!([-10, 1]),
            1 => change["moves"][0]["position_mm"] = json!([-11, 1]),
            2 => change["moves"][0]["position_mm"] = json!([-4, -11]),
            3 => change["moves"][0]["position_mm"] = json!([8, 0]),
            4 => change["moves"][0]["index"] = json!(2),
            5 => change["kind"] = json!("hole"),
            6 => bad["source"]["state"]["definition"]["centers"][0]["anchor_mm"] = Value::Null,
            _ => bad["source"]["state"]["definition"]["centers"][0]["anchor_mm"] = json!([-3, 0]),
        }
        assert_eq!(
            c.call("assembly_cut_edit_plan", bad)["result"]["isError"],
            true,
            "case {i}"
        );
    }
}

#[test]
fn cross_sketch_sweep_inputs() {
    let mut c = Client::new();
    let recipe: Value =
        serde_json::from_str(include_str!("../examples/cross_sketch_sweep.json")).unwrap();
    let report = c.ok("recipe_impact", json!({"recipe":recipe,"step":8}));
    assert_eq!(report["steps"][5]["direct_inputs"], json!([2, 3]));
    assert_eq!(report["steps"][6]["direct_inputs"], json!([4, 5]));
    assert_eq!(report["steps"][7]["direct_inputs"], json!([1, 6]));
    let mut guided = recipe.clone();
    guided["steps"][7]["input"]["guide"] = json!({"kind":"rail","path":"JoinedTrack","scaling":"xy","segments":[{"kind":"fixed_spline","index":1}]});
    let info = c.ok("recipe_impact", json!({"recipe":guided,"step":8}));
    assert_eq!(info["steps"][7]["direct_inputs"], json!([1, 6, 7]));
    let mut raw = recipe.clone();
    raw["steps"][7]["input"]["segments"] = recipe["steps"][5]["input"]["curve"]["segments"].clone();
    raw["steps"][7]["input"]["path"] = json!("Spine1");
    c.ok("validate_model", raw.clone());
    for i in 0..12 {
        let mut bad = guided.clone();
        let cut = &mut bad["steps"][7]["input"];
        match i {
            0 => cut["segments"][0]["index"] = json!(0),
            1 => cut["segments"][0]["sketch"] = json!("NoSuchPath"),
            2 => cut["guide"]["segments"][0]["kind"] = json!("point"),
            3 => cut["guide"]["segments"] = json!([]),
            4 => cut["segments"]
                .as_array_mut()
                .unwrap()
                .push(json!({"kind":"fixed_spline","sketch":"joinedSpine","index":1})),
            5 => cut["guide"]["path"] = json!("JoinedSpine"),
            6 => {
                cut["path"] = json!("Spine1");
                cut["segments"] = raw["steps"][7]["input"]["segments"].clone();
            }
            7 => {
                cut["guide"]["segments"] = recipe["steps"][6]["input"]["curve"]["segments"].clone()
            }
            8 => {
                bad["steps"][5]["input"]["curve"]["segments"][1] =
                    json!({"kind":"fixed_spline","sketch":"sPiNe1","index":1})
            }
            9 => bad["steps"][5]["input"]["curve"]["segments"][1]["kind"] = json!("arc"),
            10 => bad["steps"][5]["input"]["curve"]["segments"][1]["sketch"] = json!("JoinedSpine"),
            _ => bad["steps"][5]["input"]["curve"]["segments"] = json!([]),
        }
        assert_eq!(
            c.call("validate_model", bad)["result"]["isError"],
            true,
            "case {i}"
        );
    }
}

#[test]
fn recipe_paths() {
    let mut c = Client::new();
    let plan: Value = serde_json::from_str(include_str!("../examples/datums.json")).unwrap();
    let mid = c.ok("recipe_impact", json!({"recipe":plan,"step":4}));
    assert_eq!(mid["steps"][3]["direct_inputs"], json!([1, 2, 3]));
    assert_eq!(mid["steps"][3]["writes"], json!(["plane:baseplane"]));
    assert_eq!(mid["upstream_paths"], json!([[1, 4], [2, 4], [3, 4]]));
    assert_eq!(mid["downstream_paths"], json!([[4, 5], [4, 5, 6]]));
    for i in [0, 7] {
        assert_eq!(
            c.call("recipe_impact", json!({"recipe":plan,"step":i}))["result"]["isError"],
            true
        );
    }
    let mut recipe: Value =
        serde_json::from_str(include_str!("../examples/reference_frame.json")).unwrap();
    recipe["steps"].as_array_mut().unwrap().push(json!({"op":"work_geometry","input":{
        "kind":"derived","name":"AxisFollower","method":"parallel_axis","refs":[{"kind":"axis","name":"ToolAxis"},{"kind":"point","name":"Anchor2"}]}}));
    let edit = c.ok("recipe_impact", json!({"recipe":recipe,"step":5}));
    assert_eq!(edit["steps"][4]["direct_inputs"], json!([2, 4]));
    assert_eq!(edit["steps"][9]["direct_inputs"], json!([3, 5]));
    assert_eq!(edit["downstream_paths"], json!([[5, 10]]));
    let slice: Value = serde_json::from_str(include_str!("../examples/curve_slices.json")).unwrap();
    let path = c.ok("recipe_impact", json!({"recipe":slice,"step":1}));
    assert_eq!(
        path["downstream_paths"],
        json!([[1, 2], [1, 2, 3], [1, 2, 3, 4]])
    );
}

#[test]
fn gap_precision_contract() {
    let mut c = Client::new();
    let mut req = json!({"source":{"path":"C:\\missing.ipt"},"first":{"body":1},"second":{"body":1},"first_edge":1,"second_edge":2,"tolerance_mm":0.5});
    for (name, val, why) in [
        ("max_samples", 10., "requires max_error_mm"),
        ("max_error_mm", 0., "Invalid max_error_mm"),
        ("max_error_mm", 0.1, "intervals+1"),
    ] {
        req[name] = if name == "max_samples" {
            json!(val as usize)
        } else {
            json!(val)
        };
        let r = c.call("edge_gap", req.clone());
        assert_eq!(r["result"]["isError"], true);
        assert!(
            r["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains(why),
            "{r}"
        );
    }
}

#[test]
#[ignore = "Requires Inventor 2023 Apprentice and Web samples"]
fn native_gap_bounds() {
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    let mut c = Client::new();
    let file = |name: &str| std::path::Path::new(&root).join(name);
    let mut req = json!({"source":{"path":file("my_part1.ipt")},"first":{"body":1},"second":{"body":1},"first_edge":1,"second_edge":1,"intervals":2,"tolerance_mm":0.01,"max_error_mm":0.0001});
    let r = c.ok("edge_gap", req.clone());
    assert_eq!(r["tolerance_status"], "within", "{r}");
    req["second_edge"] = json!(2);
    let r = c.ok("edge_gap", req.clone());
    assert_eq!(r["tolerance_status"], "outside", "{r}");
    assert_eq!(r["uncertainty_mm"], 0.);
    assert_eq!(r["first_to_second"]["samples"], 3);
    let name = file("scissor_spring-1.ipt");
    let edges = c.ok(
        "file_geometry",
        json!({"path":name,"body":1,"selection":"edges"}),
    );
    let ids = edges["items"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
        .filter_map(|(i, e)| e["radius_mm"].as_f64().map(|_| i + 1))
        .take(2)
        .collect::<Vec<_>>();
    assert_eq!(ids.len(), 2);
    req["source"]["path"] = json!(name);
    req["first_edge"] = json!(ids[0]);
    req["second_edge"] = json!(ids[1]);
    req["max_error_mm"] = json!(0.01);
    let adaptive = c.ok("edge_gap", req.clone());
    let low = adaptive["bounds_mm"][0].as_f64().unwrap();
    let high = adaptive["bounds_mm"][1].as_f64().unwrap();
    assert!(low <= high && high - low <= 0.01, "{adaptive}");
    req.as_object_mut().unwrap().remove("max_error_mm");
    req["intervals"] = json!(256);
    let dense = c.ok("edge_gap", req);
    let witness = dense["max_sample_gap_mm"].as_f64().unwrap();
    assert!(witness <= high + 1e-7, "{dense} {adaptive}");
}

fn sheet_pair() -> Value {
    json!({"steps":[
        {"op":"sketch","input":{"name":"BaseA","plane":"XY","entities":[{"kind":"line","start":[0,0],"end":[20,0]}]}},
        {"op":"extrude","input":{"name":"SheetA","sketch":"BaseA","operation":"surface","direction":"positive","distance_mm":12}},
        {"op":"sketch","input":{"name":"BaseB","plane":"XY","entities":[{"kind":"line","start":[20,0],"end":[20,10]}]}},
        {"op":"extrude","input":{"name":"SheetB","sketch":"BaseB","operation":"surface","direction":"positive","distance_mm":12}}
    ]})
}
fn auto_stitch() -> Value {
    json!({"action":"stitch","name":"Joined","work_surfaces":[1,2],"tolerance_mm":0.01,"keep_surface":false,
        "fit":{"seams":[[[1,2],[2,3]]],"max_error_mm":0.0005,"margin_mm":0.001}})
}
#[test]
fn split_seam_contract() {
    let mut c = Client::new();
    let steps = |s: Value| {
        let mut edit = auto_stitch();
        edit["work_surfaces"] = json!([1, 2, 3]);
        edit["fit"]["seams"] = s;
        json!([{"op":"surface","input":{"edit":edit}}])
    };
    for seam in [
        json!([[1, 2], [[2, 3], [3, 4]]]),
        json!([[[1, 2], [1, 3]], [[3, 1], [2, 4]]]),
    ] {
        let ok = c.ok("validate_model", json!({"steps":steps(json!([seam]))}));
        assert_eq!(ok["valid"], true);
    }
    for (seams, error) in [
        (json!([[[1, 1], []]]), "1..16"),
        (json!([[[1, 1], [[2, 1], [1, 3]]]]), "two different"),
        (json!([[[1, 1], [[2, 1], [2, 1]]]]), "Repeated seam"),
        (json!([[[1, 1], [[2, 1], [3, 0]]]]), "Indices start"),
        (json!([[[1, 1], [[2, 1], [4, 1]]]]), "Unlisted"),
        (json!([[[1, 1], [[2, 1], [2, 2]]]]), "connect all"),
        (
            json!([[[1, 1], (1..=17).map(|i| [2, i]).collect::<Vec<_>>()]]),
            "1..16",
        ),
    ] {
        rejected(&mut c, steps(seams), error);
    }
    let query = json!({"source":{"path":"C:\\missing.ipt"},"first":{"body":1},"second":{"body":2},"tolerance_mm":0.01});
    for (edges, error) in [
        (json!([1, 2]), "requires max_error_mm"),
        (json!([]), "1..16"),
        (json!([0, 2]), "Indices start"),
        (json!([2,{"target":{"body":1},"edge":2}]), "Repeated chain"),
        (
            json!([2,{"target":{"work_surface":0,"body":1},"edge":3}]),
            "Indices start",
        ),
    ] {
        let mut q = query.clone();
        q["first_edge"] = edges;
        q["second_edge"] = json!(1);
        let out = c.call("edge_gap", q);
        assert!(
            out["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains(error),
            "{out}"
        );
    }
    for (opt, error) in [
        (json!({"max_edges":1}), "2..16"),
        (json!({"max_edges":17}), "2..16"),
        (
            json!({"max_edges":4,"additional_second":[{"body":1}]}),
            "distinct",
        ),
    ] {
        let mut q = query.clone();
        q["chain_search"] = opt;
        let out = c.call("surface_gaps", q);
        assert!(
            out["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains(error),
            "{out}"
        );
    }
}

#[test]
#[ignore = "Requires Inventor Apprentice 2023 and the Web sample IPTs"]
fn native_chain_gaps() {
    let mut c = Client::new();
    let req = |file: &str, a: Value, b: Value| json!({"source":web_source(file),"first":{"body":1},"second":{"body":1},"first_edge":a,"second_edge":b,"intervals":4,"max_error_mm":0.002,"tolerance_mm":2.05});
    let cube = "my_part1.ipt";
    for (a, b, expected) in [
        (json!([1, 2, 3, 4]), json!([10, 12, 5, 8]), 50.8),
        (json!([1, 2, 3, 4]), json!([3, 2, 1, 4]), 0.),
        (json!(1), json!([2, 3, 4]), 50.8),
        (json!([1, 2]), json!([5, 12]), 50.8 * 2.0_f64.sqrt()),
    ] {
        let r = c.ok("edge_gap", req(cube, a, b));
        assert!(
            (r["bounds_mm"][0].as_f64().unwrap() - expected).abs() < 1e-8,
            "{r}"
        );
        assert!(r["uncertainty_mm"].as_f64().unwrap() < 1e-8);
    }
    let bad = c.call("edge_gap", req(cube, json!(1), json!([1, 3])));
    assert!(
        bad["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("Disconnected")
    );
    let file = "scissor_spring-1.ipt";
    for b in [json!([3, 7, 10, 13]), json!([13, 10, 7, 3])] {
        let q = req(file, json!([1, 5, 8, 11]), b);
        let r = c.ok("edge_gap", q.clone());
        assert_eq!(r["tolerance_status"], "within");
        assert_eq!(r["converged"], true);
        assert!((r["bounds_mm"][0].as_f64().unwrap() - 2.).abs() < 1e-7);
        assert!(r["bounds_mm"][1].as_f64().unwrap() <= 2.002001);
        let mut limited = q;
        limited["max_samples"] = r["initial_samples"].clone();
        limited["tolerance_mm"] = json!(2.00001);
        let coarse = c.ok("edge_gap", limited.clone());
        assert_eq!(coarse["stopped_by"], "sample_limit");
        assert_eq!(coarse["tolerance_status"], "unresolved");
        limited["max_samples"] = json!(6);
        let err = c.call("edge_gap", limited);
        assert!(
            err["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains("initial samples")
        );
    }
}

#[test]
#[ignore = "Requires Inventor 2023 Apprentice and Web sample IPTs"]
fn matching_unordered_native_edges() {
    let mut c = Client::new();
    let make = |name: &str, left: Value, right: Value, tol: f64| {
        json!({
            "source":web_source(name),"first":[{"target":{"body":1},"edges":left}],
            "second":[{"target":{"body":1},"edges":right}],
            "tolerance_mm":tol,"max_error_mm":0.002,"margin_mm":0.001
        })
    };
    let cube = make(
        "my_part1.ipt",
        json!([3, 2, 4, 1]),
        json!([12, 5, 10, 8]),
        50.81,
    );
    let r = c.ok("match_seams", cube.clone());
    assert_eq!(r["matches"].as_array().unwrap().len(), 1, "{r}");
    assert_eq!(r["matches"][0]["closed"], true);
    assert_eq!(r["matches"][0]["bounds_mm"], json!([50.8, 50.8]));
    assert!(r["stitch_input"].is_null());
    assert_eq!(r["ambiguous"], false);
    let mut narrow = cube.clone();
    narrow["tolerance_mm"] = json!(50.79);
    assert_eq!(c.ok("match_seams", narrow)["matches"], json!([]));
    let mut stale = cube;
    stale["source"]["geometry_version"] = json!("outdated");
    assert!(
        c.call("match_seams", stale)["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("Stale geometry")
    );
    let mut spring = make(
        "scissor_spring-1.ipt",
        json!([8, 1, 11, 5]),
        json!([7, 13, 10, 3]),
        2.01,
    );
    let full = c.ok("match_seams", spring.clone());
    let row = &full["matches"][0];
    assert_eq!(row["closed"], false);
    assert_eq!(full["matches"].as_array().unwrap().len(), 1);
    assert!((row["bounds_mm"][0].as_f64().unwrap() - 2.).abs() < 1e-6);
    let measured=c.ok("edge_gap",json!({"source":spring["source"],"first":{"body":1},"second":{"body":1},
        "first_edge":row["first_edge"],"second_edge":row["second_edge"],"max_error_mm":0.002,"tolerance_mm":2.009}));
    assert_eq!(measured["bounds_mm"], row["bounds_mm"]);
    spring["second"][0]["edges"] = json!([13, 10, 3]);
    let split = c.ok("match_seams", spring);
    assert_eq!(split["matches"].as_array().unwrap().len(), 2);
    assert_eq!(split["ambiguous"], false);
    assert_eq!(split["unresolved"], 0);
}

#[test]
#[ignore = "Requires 2023 Apprentice and installed sample IPTs"]
fn native_bridge_plans() {
    let mut c = Client::new();
    let spec = |file: &str, a: &[i32], b: &[i32]| {
        let side = |ids: &[i32]| {
            ids.iter()
                .map(|i| json!({"target":{"body":1},"edge":i}))
                .collect::<Vec<_>>()
        };
        json!({"source":web_source(file),"bridge":{"name":"Span","first":side(a),"second":side(b),"max_span_mm":100.}})
    };
    let cube = "my_part1.ipt";
    let mut q = spec(cube, &[1], &[10]);
    let r = c.ok("bridge_plan", q.clone());
    assert_eq!(r["connector_count"], 2);
    assert_eq!(r["can_apply"], false);
    assert!(r["surface_input"].is_null());
    assert_eq!(r["fingerprint"].as_str().unwrap().len(), 64);
    assert!((r["span_upper_mm"].as_f64().unwrap() - 50.8).abs() < 1e-7);
    assert!((r["projected_area_mm2"].as_f64().unwrap() - 2580.64).abs() < 1e-6);
    q["bridge"]["pairing"] = json!(if r["reverse_second"] == true {
        "forward"
    } else {
        "reverse"
    });
    for invalid in [
        q,
        spec(cube, &[1, 3], &[10]),
        spec(cube, &[1, 2, 3, 4], &[10]),
    ] {
        assert_eq!(c.call("bridge_plan", invalid)["result"]["isError"], true);
    }
    assert_eq!(
        c.ok("bridge_plan", spec(cube, &[1], &[2]))["connector_count"],
        1
    );
    assert_eq!(
        c.ok("bridge_plan", spec(cube, &[1, 2], &[3, 4]))["connector_count"],
        0
    );
    let mut arc = spec("scissor_spring-1.ipt", &[1, 5], &[7, 3]);
    let rough = c.ok("bridge_plan", arc.clone());
    arc["bridge"]["chord_error_mm"] = json!(0.001);
    let fine = c.ok("bridge_plan", arc.clone());
    assert_ne!(rough["fingerprint"], fine["fingerprint"]);
    assert!(fine["sample_count"].as_u64().unwrap() > rough["sample_count"].as_u64().unwrap());
    assert!((fine["sampled_max_span_mm"].as_f64().unwrap() - 2.).abs() < 1e-6);
    assert!(fine["span_upper_mm"].as_f64().unwrap() <= 2.00201);
    assert!(
        (fine["preview_strip_area_mm2"].as_f64().unwrap()
            - 2. * fine["rail_lengths_mm"][0].as_f64().unwrap())
        .abs()
            < 0.002
    );
    arc["source"]["geometry_version"] = json!("obsolete");
    assert_eq!(c.call("bridge_plan", arc)["result"]["isError"], true);
}

#[test]
#[ignore = "Requires 2023 Apprentice and installed sample IPTs"]
fn native_closed_cap_plans() {
    let mut c = Client::new();
    let source = web_source("bevel_gear-1.ipt");
    let mut cap = json!({"name":"HubCap","target":{"body":1},"face":2,"max_perimeter_mm":40.});
    let preview = |c: &mut Client, b: &Value| c.ok("cap_plan", json!({"source":source,"cap":b}));
    let plan = preview(&mut c, &cap);
    assert_eq!(plan["solid"], true);
    assert_eq!(plan["outer_face_loops"], 1);
    assert_eq!(plan["total"], 1);
    assert_eq!(plan["rejected"], json!([]), "{plan}");
    let ring = &plan["items"][0];
    assert_eq!(ring["cap"]["seed_edge"], 3);
    assert_eq!(ring["kind"], "inner_loop");
    assert_eq!(ring["can_apply"], false);
    assert_eq!(ring["free_boundary"], false);
    assert!(ring["surface_input"].is_null());
    let length = 12.7 * std::f64::consts::PI;
    assert!((ring["perimeter_mm"].as_f64().unwrap() - length).abs() < 1e-6);
    assert!(ring["fingerprint"].as_str().unwrap().len() == 64);
    let seeded = preview(&mut c, &ring["cap"]);
    assert_eq!(seeded["items"][0]["outline_mm"], ring["outline_mm"]);
    cap["max_perimeter_mm"] = json!(39.);
    let narrow = preview(&mut c, &cap);
    assert!(
        narrow["items"][0]["blockers"]
            .to_string()
            .contains("max_perimeter_mm")
    );
    cap["seed_edge"] = json!(1);
    assert_eq!(
        c.call("cap_plan", json!({"source":source,"cap":cap}))["result"]["isError"],
        true
    );
    cap["seed_edge"] = Value::Null;
    cap["face"] = Value::Null;
    let cube = c.ok(
        "cap_plan",
        json!({"source":web_source("my_part1.ipt"),"cap":cap}),
    );
    assert_eq!(cube["outer_face_loops"], 6);
    assert_eq!(cube["total"], 0);
    assert_eq!(cube["items"], json!([]));
}

#[test]
#[ignore = "Requires 2023 Apprentice and nested IPT fixtures"]
fn native_patch_regions() {
    let Some(base) = std::env::var_os("INVENTOR_TEST_NESTED") else {
        return;
    };
    let file = std::path::Path::new(&base).join("Imported Components/coupler/coupler.ipt");
    let source = json!({"path":file});
    let mut c = Client::new();
    let mut args = json!({"source":source,"target":{"body":1},"edges":[3,7],"additional":[{"target":{"body":3},"edges":[3]},{"target":{"body":2},"edges":[25,29,2]}]});
    let graph = c.ok("patch_paths", args.clone());
    assert_eq!(graph["total"], 6);
    assert_eq!(graph["curve_pairs_checked"], 11);
    assert_eq!(graph["unresolved_curve_edges"], json!([]));
    assert_eq!(graph["coincident_curve_groups"], json!([]));
    let mut probe = args.clone();
    probe["route"] = json!({"point_mm":[4.267,2.286,8.4981],"normal":[0,1,0]});
    for (min, expected) in [
        (
            0.,
            json!({"target":{"body":2,"work_surface":null},"edge":29}),
        ),
        (1.2, json!(3)),
        (
            1.8,
            json!({"target":{"body":2,"work_surface":null},"edge":25}),
        ),
    ] {
        probe["route"]["min_clearance_mm"] = json!(min);
        let selected = c.ok("patch_paths", probe.clone());
        assert_eq!(
            selected["route"]["ring"]["edges"][0], expected,
            "{selected}"
        );
    }
    let rings: Vec<_> = graph["items"]
        .as_array()
        .unwrap()
        .iter()
        .map(|r| r["ring"].clone())
        .collect();
    args["seed_edge"] = json!({"target":{"body":2},"edge":25});
    let seeded = c.ok("patch_paths", args);
    assert_eq!(seeded["total"], 1);
    assert_eq!(seeded["items"][0]["ring"], rings[3]);
    let mut spec =
        json!({"name":"Hub","partition":true,"rings":rings,"outer_ring":4,"max_perimeter_mm":58});
    let r = c.ok("patch_plan", json!({"source":source,"patch":spec}));
    assert_eq!(r["region_count"], 3);
    assert_eq!(r["hole_count"], 3);
    assert_eq!(r["regions"][2]["name"], "Hub_3");
    assert_eq!(r["rings"][1]["depth"], 3);
    assert_eq!(r["rings"][4]["role"], "island");
    assert!((r["projected_area_mm2"].as_f64().unwrap() - 9.58432).abs() < 0.0001);
    assert_eq!(r["can_apply"], false);
    assert!(r["surface_input"].is_null());
    spec["partition"] = json!(false);
    assert_eq!(
        c.call("patch_plan", json!({"source":source,"patch":spec}))["result"]["isError"],
        true
    );
}

fn scenario_conical_fillet(c: &mut Client) {
    use std::f64::consts::PI;
    let part = c.ok(
        "build_model",
        serde_json::from_str(include_str!("../examples/conical_fillet.json")).unwrap(),
    );
    let doc = &part["document"]["document_id"];
    let geometry = c.ok(
        "geometry",
        json!({"document_id":doc,"body":1,"selection":"edges"}),
    );
    let version = &geometry["geometry_version"];
    let rim = |x: f64, r: f64| {
        let found = geometry["items"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|item| {
                item["type"] == "circle"
                    && (item["center_mm"][0].as_f64().unwrap() - x).abs() < 1e-6
                    && (item["radius_mm"].as_f64().unwrap() - r).abs() < 1e-6
            })
            .collect::<Vec<_>>();
        assert_eq!(found.len(), 1, "{geometry}");
        found[0]["index"].clone()
    };
    let a = rim(20., 15.);
    let b = rim(16., 18.);
    let source = json!({"document_id":doc,"geometry_version":version});
    let plan = c.ok(
        "fillet_screen",
        json!({"source":source,"body":1,"edges":[a,b],"radius_mm":6.}),
    );
    assert_eq!(plan["screen_complete"], true, "{plan}");
    assert_eq!(plan["conflicting_edges"].as_array().unwrap().len(), 2);
    assert!((plan["group_limit_mm"].as_f64().unwrap() - 6.).abs() < 1e-6);
    let blend = json!({"name":"TaperRounds","body":1,"chain":false,"shape":{"kind":"round","groups":[
        {"kind":"constant","edges":[a],"radius_mm":2.},{"kind":"constant","edges":[b],"radius_mm":3.}]}});
    let screen = c.ok("blend_screen", json!({"source":source,"blend":blend}));
    assert_eq!(screen["support_risk_edges"], json!([]));
    for row in screen["edges"].as_array().unwrap() {
        let wall = row["supports"]
            .as_array()
            .unwrap()
            .iter()
            .find(|s| s["support_kind"] == "conical_wall")
            .unwrap();
        assert!((wall["control_scale_limits"][0].as_f64().unwrap() - 2.5).abs() < 1e-6);
        assert!((wall["first_peer_contact"]["point_mm"][0].as_f64().unwrap() - 18.).abs() < 1e-6);
    }
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":doc}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let original = PI * (16. * 324. + 4. * (324. + 270. + 225.) / 3. - 20. * 25.);
    assert!((volume(c) - original).abs() < 0.05);
    let trial = c.ok(
        "blend_probe",
        json!({"document_id":doc,"geometry_version":version,"blend":blend}),
    );
    assert_eq!(trial["requested_succeeded"], true, "{trial}");
    assert_eq!(trial["committed"], false);
    assert!((volume(c) - original).abs() < 0.05);
    let built = c.ok(
        "blend",
        json!({"document_id":doc,"geometry_version":version,"input":blend}),
    );
    assert_eq!(built["result"]["steps"][0]["health"], 11778);
    // Rotate two right triangles minus the circular sector between the two tangencies.
    // Each tangency is 1 mm along the meridian from its original corner.
    let removed = |base: f64, r: f64, radial_sum: f64, center_offset: f64| {
        let angle = 2. * (1. / r).atan();
        let tri = r * (base + (radial_sum + 2. * center_offset) / 6.);
        let centroid =
            base + center_offset * (1. - 4. * r * (angle / 2.).sin() / (3. * angle * r.hypot(1.)));
        2. * PI * (tri - 0.5 * angle * r * r * centroid)
    };
    let expected = original - removed(15., 2., -0.4, -1.) - removed(18., 3., -0.6, -3.);
    assert!((volume(c) - expected).abs() < 0.1);
}

fn scenario_curved_legs(c: &mut Client) {
    let part = c.ok(
        "build_model",
        serde_json::from_str(include_str!("../examples/curved_legs.json")).unwrap(),
    );
    let doc = &part["document"]["document_id"];
    let geo = c.ok(
        "geometry",
        json!({"document_id":doc,"body":1,"selection":"edges"}),
    );
    let version = &geo["geometry_version"];
    let edges = geo["items"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|e| {
            e["type"] == "line"
                && ["start_mm", "end_mm"]
                    .iter()
                    .all(|&p| (e[p][2].as_f64().unwrap() - 10.).abs() < 1e-6)
        })
        .map(|e| e["index"].clone())
        .collect::<Vec<_>>();
    assert_eq!(edges.len(), 2, "{geo}");
    let source = json!({"document_id":doc,"geometry_version":version});
    for r in [2.0f64, 6.1] {
        let plan = c.ok(
            "fillet_screen",
            json!({"source":source,"body":1,"edges":edges,"radius_mm":r}),
        );
        assert_eq!(plan["screen_complete"], true, "{plan}");
        assert!(
            (plan["group_limit_mm"].as_f64().unwrap() - 6.).abs() < 1e-5,
            "{plan}"
        );
        assert_eq!(
            plan["conflicting_edges"].as_array().unwrap().len(),
            if r > 6. { 2 } else { 0 }
        );
        for row in plan["analyzed"].as_array().unwrap() {
            let top = row["supports"]
                .as_array()
                .unwrap()
                .iter()
                .find(|s| s["end_guides"]["curved_leg_edges"][0].is_number())
                .unwrap();
            assert!(top["end_guides"]["curved_leg_edges"][1].is_number());
            let expected = 4. + 2. * (100. - (r - 6.) * (r - 6.)).sqrt();
            assert!(
                (top["tangent_section"]["length_mm"].as_f64().unwrap() - expected).abs() < 0.0005,
                "{top}"
            );
        }
    }
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":doc}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let original = 10. * (144. + 200. * 0.6f64.asin());
    assert!((volume(c) - original).abs() < 0.05);
    let blend = json!({"name":"PlateRounds","body":1,"chain":false,"shape":{"kind":"round","groups":[{"kind":"constant","edges":edges,"radius_mm":2.}]}});
    let preview = c.ok("blend_screen", json!({"source":source,"blend":blend}));
    assert_eq!(preview["support_risk_edges"], json!([]), "{preview}");
    let trial = c.ok(
        "blend_probe",
        json!({"document_id":doc,"geometry_version":version,"blend":blend,"scales":[0.5]}),
    );
    assert_eq!(trial["requested_succeeded"], true, "{trial}");
    assert_eq!(trial["committed"], false);
    assert!((volume(c) - original).abs() < 0.05);
    let request = json!({"document_id":doc,"geometry_version":version,"input":blend});
    let built = c.ok("blend", request.clone());
    assert_eq!(built["committed"], true);
    assert_eq!(built["result"]["steps"][0]["health"], 11778);
    assert!((volume(c) - 2691.620686773749).abs() < 0.1);
    assert_eq!(c.call("blend", request)["result"]["isError"], true);
}

fn scenario_quarter_round(c: &mut Client) {
    let part = c.ok(
        "build_model",
        serde_json::from_str(include_str!("../examples/quarter_round.json")).unwrap(),
    );
    let doc = &part["document"]["document_id"];
    let geo = c.ok(
        "geometry",
        json!({"document_id":doc,"body":1,"selection":"edges"}),
    );
    let version = &geo["geometry_version"];
    let edges = geo["items"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|e| {
            e["type"] == "line"
                && (e["start_mm"][2].as_f64().unwrap() - e["end_mm"][2].as_f64().unwrap()).abs()
                    > 29.
                && e["start_mm"][0]
                    .as_f64()
                    .unwrap()
                    .hypot(e["start_mm"][1].as_f64().unwrap())
                    > 19.
        })
        .map(|e| e["index"].clone())
        .collect::<Vec<_>>();
    assert_eq!(edges.len(), 2, "{geo}");
    let source = json!({"document_id":doc,"geometry_version":version});
    let threshold = 20. / (1. + 2f64.sqrt());
    for r in [2.0f64, 9.] {
        let screen = c.ok(
            "fillet_screen",
            json!({"source":source,"body":1,"edges":edges,"radius_mm":r}),
        );
        assert_eq!(screen["screen_complete"], true, "{screen}");
        assert!(
            (screen["group_limit_mm"].as_f64().unwrap() - threshold).abs() < 1e-5,
            "{screen}"
        );
        assert_eq!(
            screen["conflicting_edges"].as_array().unwrap().len(),
            if r > threshold { 2 } else { 0 }
        );
        for row in screen["analyzed"].as_array().unwrap() {
            assert_eq!(
                row["generator_support"]["cases"][0]["status"],
                "inside_trims"
            );
            assert!(
                (row["first_peer_contact"]["available_mm"].as_f64().unwrap()
                    - 10. * std::f64::consts::PI)
                    .abs()
                    < 1e-5
            );
        }
    }
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":doc}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let original = 3000. * std::f64::consts::PI;
    assert!((volume(c) - original).abs() < 0.05);
    let blend = json!({"name":"CylinderRounds","body":1,"chain":false,"shape":{"kind":"round","groups":[{"kind":"constant","edges":edges,"radius_mm":2.}]}});
    let preview = c.ok("blend_screen", json!({"source":source,"blend":blend}));
    assert_eq!(preview["support_risk_edges"], json!([]), "{preview}");
    let trial = c.ok(
        "blend_probe",
        json!({"document_id":doc,"geometry_version":version,"blend":blend,"scales":[0.5]}),
    );
    assert_eq!(trial["requested_succeeded"], true, "{trial}");
    assert_eq!(trial["committed"], false);
    assert!((volume(c) - original).abs() < 0.05);
    let request = json!({"document_id":doc,"geometry_version":version,"input":blend});
    let built = c.ok("blend", request.clone());
    assert_eq!(built["committed"], true);
    assert_eq!(built["result"]["steps"][0]["health"], 11778);
    assert!((volume(c) - 9363.854898814014).abs() < 0.1);
    assert_eq!(c.call("blend", request)["result"]["isError"], true);
}

fn scenario_trimmed_torus(c: &mut Client) {
    let part = c.ok(
        "build_model",
        serde_json::from_str(include_str!("../examples/trimmed_torus.json")).unwrap(),
    );
    let doc = &part["document"]["document_id"];
    let geo = c.ok(
        "geometry",
        json!({"document_id":doc,"body":1,"selection":"edges"}),
    );
    let version = &geo["geometry_version"];
    let edges = geo["items"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|e| {
            e["type"] == "bspline" && (e["point_mm"][1].as_f64().unwrap() - 5.).abs() < 1e-4
        })
        .map(|e| e["index"].clone())
        .collect::<Vec<_>>();
    assert!(edges.len() >= 2, "{geo}");
    let source = json!({"document_id":doc,"geometry_version":version});
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":doc}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let original = 2333.040199666731;
    assert!((volume(c) - original).abs() < 0.05);
    for radius in [0.5, 5., 5.1] {
        let plan = c.ok(
            "fillet_screen",
            json!({"source":source,"body":1,"edges":edges,"radius_mm":radius}),
        );
        assert_eq!(plan["screen_complete"], false);
        assert!(plan["group_limit_mm"].is_null());
        let rows = plan["sampled_edges"].as_array().unwrap();
        assert_eq!(rows.len(), edges.len(), "{plan}");
        for row in rows {
            let side = row["surfaces"]
                .as_array()
                .unwrap()
                .iter()
                .position(|v| v == "torus")
                .unwrap();
            let state = &row["cases"][0];
            assert!((state["collapse_limits_mm"][side].as_f64().unwrap() - 5.).abs() < 1e-6);
            if radius >= 5. {
                assert_eq!(state["stations"], "!!!!!!!");
                assert_eq!(state["collapsed_sides"], json!([(["A", "B"][side])]));
                assert!(
                    plan["conflicting_edges"]
                        .as_array()
                        .unwrap()
                        .contains(&row["edge"])
                );
            } else {
                assert_eq!(state["samples"].as_array().unwrap().len(), 7, "{state}");
                for sample in state["samples"].as_array().unwrap() {
                    let p = &sample["center_mm"];
                    let (x, y, z) = (
                        p[0].as_f64().unwrap(),
                        p[1].as_f64().unwrap(),
                        p[2].as_f64().unwrap(),
                    );
                    assert!(
                        (y - 5.5).abs() < 1e-5 && (x.hypot(y.hypot(z) - 20.) - 4.5).abs() < 1e-5,
                        "{sample}"
                    );
                }
            }
        }
    }
    let blend = json!({"name":"EndRounds","body":1,"chain":false,"shape":{"kind":"round","groups":[{"kind":"constant","edges":edges,"radius_mm":0.5}]}});
    let trial = c.ok(
        "blend_probe",
        json!({"document_id":doc,"geometry_version":version,"blend":blend,"scales":[0.5]}),
    );
    assert_eq!(trial["requested_succeeded"], true, "{trial}");
    assert_eq!(trial["committed"], false);
    assert!((volume(c) - original).abs() < 0.05);
    let request = json!({"document_id":doc,"geometry_version":version,"input":blend});
    let built = c.ok("blend", request.clone());
    assert_eq!(built["committed"], true);
    assert_eq!(built["result"]["steps"][0]["health"], 11778);
    assert!((volume(c) - 2330.7028983636646).abs() < 0.1);
    assert_eq!(c.call("blend", request)["result"]["isError"], true);
}
fn scenario_ellipse_round(c: &mut Client) {
    let part = c.ok(
        "build_model",
        serde_json::from_str(include_str!("../examples/ellipse_round.json")).unwrap(),
    );
    let doc = &part["document"]["document_id"];
    let geo = c.ok(
        "geometry",
        json!({"document_id":doc,"body":1,"selection":"edges"}),
    );
    let version = &geo["geometry_version"];
    let edges = geo["items"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|e| {
            matches!(e["type"].as_str(), Some("ellipse" | "bspline"))
                && (e["point_mm"][2].as_f64().unwrap() - 10.).abs() < 1e-6
        })
        .map(|e| e["index"].clone())
        .collect::<Vec<_>>();
    assert!(!edges.is_empty(), "{geo}");
    let source = json!({"document_id":doc,"geometry_version":version});
    let plan = c.ok(
        "fillet_screen",
        json!({"source":source,"body":1,"edges":edges,"radius_mm":2.}),
    );
    assert_eq!(plan["screen_complete"], false);
    assert!(plan["group_limit_mm"].is_null());
    let samples = plan["sampled_edges"].as_array().unwrap();
    assert_eq!(samples.len(), edges.len(), "{plan}");
    for row in samples {
        let case = &row["cases"][0];
        assert_eq!(case["stations"], "+++++++", "{case}");
        assert_eq!(case["signed_offset_mm"], -2.);
        for q in case["samples"].as_array().unwrap() {
            let p = &q["point_mm"];
            let (x, y) = (p[0].as_f64().unwrap(), p[1].as_f64().unwrap());
            let (u, v) = (x / 400., y / 144.);
            let len = u.hypot(v);
            let center = [x - 2. * u / len, y - 2. * v / len, 8.];
            for (k, coord) in center.into_iter().enumerate() {
                assert!(
                    (q["center_mm"][k].as_f64().unwrap() - coord).abs() < 1e-4,
                    "{q}"
                );
            }
        }
    }
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":doc}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let original = 2400. * std::f64::consts::PI;
    assert!((volume(c) - original).abs() < 0.05);
    let blend = json!({"name":"OvalRounds","body":1,"chain":false,"shape":{"kind":"round","groups":[{"kind":"constant","edges":edges,"radius_mm":2.}]}});
    let preview = c.ok("blend_screen", json!({"source":source,"blend":blend}));
    assert_eq!(preview["support_risk_edges"], json!([]), "{preview}");
    assert_eq!(preview["contact_uncertain"], json!([]), "{preview}");
    assert_eq!(preview["contact_warnings"], json!([]), "{preview}");
    assert_eq!(
        preview["sampled_edges"].as_array().unwrap().len(),
        edges.len()
    );
    let trial = c.ok(
        "blend_probe",
        json!({"document_id":doc,"geometry_version":version,"blend":blend,"scales":[0.5]}),
    );
    assert_eq!(trial["requested_succeeded"], true, "{trial}");
    assert_eq!(trial["committed"], false);
    assert!((volume(c) - original).abs() < 0.05);
    let request = json!({"document_id":doc,"geometry_version":version,"input":blend});
    let built = c.ok("blend", request.clone());
    assert_eq!(built["committed"], true);
    assert_eq!(built["result"]["steps"][0]["health"], 11778);
    assert!((volume(c) - 7454.581599634425).abs() < 0.1);
    assert_eq!(c.call("blend", request)["result"]["isError"], true);
}

fn scenario_mixed_fillet(c: &mut Client) {
    let part = c.ok(
        "build_model",
        serde_json::from_str(include_str!("../examples/mixed_fillet.json")).unwrap(),
    );
    let doc = &part["document"]["document_id"];
    let geo = c.ok(
        "geometry",
        json!({"document_id":doc,"body":1,"selection":"edges"}),
    );
    let version = &geo["geometry_version"];
    let edges = geo["items"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|e| e["type"] == "circle" && e["center_mm"][0].as_f64().unwrap().abs() < 1e-6)
        .map(|e| e["index"].clone())
        .collect::<Vec<_>>();
    assert_eq!(edges.len(), 2, "{geo}");
    let source = json!({"document_id":doc,"geometry_version":version});
    let limit = 1440f64.sqrt() - 36.;
    for r in [1., 2.] {
        let plan = c.ok(
            "fillet_screen",
            json!({"source":source,"body":1,"edges":edges,"radius_mm":r}),
        );
        assert_eq!(plan["screen_complete"], true, "{plan}");
        assert!(
            (plan["group_limit_mm"].as_f64().unwrap() - limit).abs() < 1e-5,
            "{plan}"
        );
        assert_eq!(
            plan["conflicting_edges"].as_array().unwrap().len(),
            if r > limit { 2 } else { 0 }
        );
        for row in plan["analyzed"].as_array().unwrap() {
            assert!((row["local_limit_mm"].as_f64().unwrap() - limit).abs() < 1e-5);
        }
    }
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":doc}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let original = 1152. * std::f64::consts::PI;
    assert!((volume(c) - original).abs() < 0.05);
    let blend = json!({"name":"BoredDomeRounds","body":1,"chain":false,"shape":{"kind":"round","groups":[{"kind":"constant","edges":edges,"radius_mm":1.}]}});
    let preview = c.ok("blend_screen", json!({"source":source,"blend":blend}));
    assert_eq!(preview["support_risk_edges"], json!([]), "{preview}");
    let trial = c.ok(
        "blend_probe",
        json!({"document_id":doc,"geometry_version":version,"blend":blend,"scales":[0.5]}),
    );
    assert_eq!(trial["requested_succeeded"], true, "{trial}");
    assert_eq!(trial["committed"], false);
    assert!((volume(c) - original).abs() < 0.05);
    let request = json!({"document_id":doc,"geometry_version":version,"input":blend});
    let built = c.ok("blend", request.clone());
    assert_eq!(built["committed"], true);
    assert_eq!(built["result"]["steps"][0]["health"], 11778);
    assert!((volume(c) - 3568.345692677075).abs() < 0.1);
    assert_eq!(c.call("blend", request)["result"]["isError"], true);
}

fn scenario_rolling_fillet(c: &mut Client) {
    for (recipe, kind, radius, expected, original, rounded) in [
        (
            include_str!("../examples/hemisphere_fillet.json"),
            "sphere",
            2.,
            1,
            16755.160819145574,
            16630.6404961277,
        ),
        (
            include_str!("../examples/torus_fillet.json"),
            "torus",
            1.,
            2,
            5458.400976142975,
            5379.307388192539,
        ),
    ] {
        let part = c.ok("build_model", serde_json::from_str(recipe).unwrap());
        let doc = &part["document"]["document_id"];
        let geometry = c.ok(
            "geometry",
            json!({"document_id":doc,"body":1,"selection":"edges"}),
        );
        let version = &geometry["geometry_version"];
        let edges = geometry["items"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|e| {
                e["type"] == "circle" && (e["radius_mm"].as_f64().unwrap() - 20.).abs() < 1e-6
            })
            .map(|e| e["index"].clone())
            .collect::<Vec<_>>();
        assert_eq!(edges.len(), expected, "{geometry}");
        let source = json!({"document_id":doc,"geometry_version":version});
        let plan = c.ok(
            "fillet_screen",
            json!({"source":source,"body":1,"edges":edges,"radius_mm":radius}),
        );
        assert_eq!(plan["screen_complete"], true, "{plan}");
        assert_eq!(plan["conflicting_edges"], json!([]), "{plan}");
        let a: f64 = if kind == "torus" { 5. } else { 20. };
        let h = (a * a - 2. * a * radius).sqrt();
        for item in plan["analyzed"].as_array().unwrap() {
            let data = &item["rolling_support"];
            assert_eq!(data["convex"], true, "{item}");
            let case = &data["cases"][0];
            assert_eq!(case["status"], "inside_trims");
            assert!(case["supported_fraction"].as_f64().unwrap() > 0.99999);
            for (j, side) in item["supports"].as_array().unwrap().iter().enumerate() {
                let travel = if side["support_kind"] == kind {
                    a * (radius / (a - radius)).asin()
                } else {
                    a - h
                };
                assert!(
                    (case["setbacks_mm"][j].as_f64().unwrap() - travel).abs() < 1e-5,
                    "{item}"
                );
            }
        }
        let volume = |c: &mut Client| {
            c.ok("mass_properties", json!({"document_id":doc}))["volume_mm3"]
                .as_f64()
                .unwrap()
        };
        assert!((volume(c) - original).abs() < 0.05);
        let blend = json!({"name":"RollingRounds","body":1,"chain":false,"shape":{"kind":"round","groups":[{"kind":"constant","edges":edges,"radius_mm":radius}]}});
        let preview = c.ok("blend_screen", json!({"source":source,"blend":blend}));
        assert_eq!(preview["support_risk_edges"], json!([]), "{preview}");
        let trial = c.ok(
            "blend_probe",
            json!({"document_id":doc,"geometry_version":version,"blend":blend,"scales":[0.5]}),
        );
        assert_eq!(trial["requested_succeeded"], true, "{trial}");
        assert_eq!(trial["committed"], false);
        assert!((volume(c) - original).abs() < 0.05);
        let request = json!({"document_id":doc,"geometry_version":version,"input":blend});
        let built = c.ok("blend", request.clone());
        assert_eq!(built["committed"], true);
        assert_eq!(built["result"]["steps"][0]["health"], 11778);
        assert!((volume(c) - rounded).abs() < 0.1);
        assert_eq!(c.call("blend", request)["result"]["isError"], true);
    }
}

fn scenario_arc_fillet(c: &mut Client) {
    use std::f64::consts::PI;
    let part = c.ok(
        "build_model",
        serde_json::from_str(include_str!("../examples/arc_fillet.json")).unwrap(),
    );
    let doc = &part["document"]["document_id"];
    let geometry = c.ok(
        "geometry",
        json!({"document_id":doc,"body":1,"selection":"edges"}),
    );
    let version = &geometry["geometry_version"];
    let edges = geometry["items"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|e| e["type"] == "arc")
        .map(|e| e["index"].clone())
        .collect::<Vec<_>>();
    assert_eq!(edges.len(), 4, "{geometry}");
    let source = json!({"document_id":doc,"geometry_version":version});
    let plan = c.ok(
        "fillet_screen",
        json!({"source":source,"body":1,"edges":edges,"radius_mm":4.}),
    );
    assert_eq!(plan["screen_complete"], true, "{plan}");
    assert!((plan["group_limit_mm"].as_f64().unwrap() - 4.).abs() < 1e-6);
    assert_eq!(plan["conflicting_edges"].as_array().unwrap().len(), 4);
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":doc}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let original = PI * (400. - 100.) * 8. / 3.;
    assert!((volume(c) - original).abs() < 0.05);
    let blend = json!({"name":"FourArcs","body":1,"chain":false,"shape":{"kind":"round","groups":[{"kind":"constant","edges":edges,"radius_mm":2.}]}});
    let preview = c.ok("blend_screen", json!({"source":source,"blend":blend}));
    assert_eq!(preview["support_risk_edges"], json!([]));
    assert_eq!(preview["unsupported_strips"], json!([]));
    for edge in preview["edges"].as_array().unwrap() {
        let arc = &edge["arc_support"];
        assert!((arc["sweep_deg"].as_f64().unwrap() - 120.).abs() < 1e-5);
        assert_eq!(arc["cases"][0]["span_count"], 1);
        assert!(arc["cases"][0]["supported_fraction"].as_f64().unwrap() > 0.99999);
    }
    let trial = c.ok(
        "blend_probe",
        json!({"document_id":doc,"geometry_version":version,"blend":blend,"scales":[0.5]}),
    );
    assert_eq!(trial["requested_succeeded"], true, "{trial}");
    assert_eq!(trial["committed"], false);
    assert!((volume(c) - original).abs() < 0.05);
    let req = json!({"document_id":doc,"geometry_version":version,"input":blend});
    let built = c.ok("blend", req.clone());
    assert_eq!(built["committed"], true);
    assert_eq!(built["result"]["steps"][0]["health"], 11778);
    // Inner and outer centroid offsets cancel for equal rounds at each end.
    let removed = 4. * PI * (20. + 10.) * 4. * (1. - PI / 4.) / 3.;
    assert!((volume(c) - (original - removed)).abs() < 0.1);
    assert_eq!(c.call("blend", req)["result"]["isError"], true);
}

fn scenario_annular_fillet(c: &mut Client) {
    use std::f64::consts::PI;
    let part = c.ok(
        "build_model",
        serde_json::from_str(include_str!("../examples/annular_fillet.json")).unwrap(),
    );
    let doc = &part["document"]["document_id"];
    let geometry = c.ok(
        "geometry",
        json!({"document_id":doc,"body":1,"selection":"edges"}),
    );
    let version = &geometry["geometry_version"];
    let edges = geometry["items"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|e| e["type"] == "circle")
        .map(|e| e["index"].clone())
        .collect::<Vec<_>>();
    assert_eq!(edges.len(), 4, "{geometry}");
    let source = json!({"document_id":doc,"geometry_version":version});
    let plan = c.ok(
        "fillet_screen",
        json!({"source":source,"body":1,"edges":edges,"radius_mm":3.}),
    );
    assert_eq!(plan["screen_complete"], true, "{plan}");
    assert!((plan["group_limit_mm"].as_f64().unwrap() - 3.).abs() < 1e-6);
    assert_eq!(plan["conflicting_edges"].as_array().unwrap().len(), 4);
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":doc}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let original = PI * (400. - 64.) * 6.;
    assert!((volume(c) - original).abs() < 0.05);
    let blend = json!({"name":"FourRims","body":1,"chain":false,"shape":{"kind":"round","groups":[{"kind":"constant","edges":edges,"radius_mm":2.}]}});
    let trial = c.ok(
        "blend_probe",
        json!({"document_id":doc,"geometry_version":version,"blend":blend,"scales":[0.5]}),
    );
    assert_eq!(trial["requested_succeeded"], true, "{trial}");
    assert_eq!(trial["committed"], false);
    assert!((volume(c) - original).abs() < 0.05);
    let req = json!({"document_id":doc,"geometry_version":version,"input":blend});
    let built = c.ok("blend", req.clone());
    assert_eq!(built["committed"], true);
    assert_eq!(built["result"]["steps"][0]["health"], 11778);
    // Inner and outer centroid offsets cancel for equal rounds at each end.
    let removed = 4. * PI * (20. + 8.) * 4. * (1. - PI / 4.);
    assert!((volume(c) - (original - removed)).abs() < 0.1);
    assert_eq!(c.call("blend", req)["result"]["isError"], true);
}

fn scenario_support_limits(c: &mut Client) {
    let part = c.ok(
        "build_model",
        serde_json::from_str(include_str!("../examples/fillet_support.json")).unwrap(),
    );
    let doc = &part["document"]["document_id"];
    let rows = c.ok(
        "geometry",
        json!({"document_id":doc,"body":1,"selection":"edges"}),
    );
    let version = &rows["geometry_version"];
    let source = json!({"document_id":doc,"geometry_version":version});
    let point = |p: &Value, q: [f64; 3]| {
        (0..3).all(|i| p[i].as_f64().is_some_and(|x| (x - q[i]).abs() < 1e-6))
    };
    let mut lines = vec![];
    let mut front = Value::Null;
    for edge in rows["items"].as_array().unwrap() {
        let (a, b) = (&edge["start_mm"], &edge["end_mm"]);
        if edge["type"] != "line" || !(point(a, [0., 0., 20.]) || point(b, [0., 0., 20.])) {
            continue;
        }
        lines.push(edge["index"].clone());
        if point(a, [60., 0., 20.]) || point(b, [60., 0., 20.]) {
            front = edge["index"].clone()
        }
    }
    assert_eq!(lines.len(), 3);
    let screen = c.ok(
        "fillet_screen",
        json!({"source":source,"body":1,"edges":[front],"radius_mm":6.}),
    );
    assert_eq!(screen["conflicting_edges"], json!([front]));
    assert!((screen["group_limit_mm"].as_f64().unwrap() - 6.).abs() < 1e-6);
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":doc}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let initial = volume(c);
    assert!((initial - (2800. - 16. * std::f64::consts::PI) * 20.).abs() < 0.05);
    let mut blend = json!({"name":"ThreeWay","body":1,"chain":false,"shape":{"kind":"round","groups":[{"kind":"constant","edges":lines,"radius_mm":1.}]}});
    let find = c.ok("blend_screen", json!({"source":source,"blend":blend}));
    let vertex = &find["corners"][0]["vertex"];
    let overrides: Vec<_> = lines
        .iter()
        .enumerate()
        .map(|(i, id)| json!({"edge":id,"distance_mm":3+i}))
        .collect();
    blend["shape"]["setbacks"] = json!([{"vertex":vertex,"distance_mm":3.,"overrides":overrides}]);
    let plan = c.ok("blend_screen", json!({"source":source,"blend":blend}));
    assert_eq!(plan["setback_overrun_edges"], json!([]));
    assert_eq!(plan["support_risk_edges"], json!([]));
    let trial = c.ok(
        "blend_probe",
        json!({"document_id":doc,"geometry_version":version,"blend":blend,"scales":[0.5]}),
    );
    assert_eq!(trial["requested_succeeded"], true, "{trial}");
    assert_eq!(trial["committed"], false);
    assert!((volume(c) - initial).abs() < 0.01);
    let req = json!({"document_id":doc,"geometry_version":version,"input":blend});
    let built = c.ok("blend", req.clone());
    assert_eq!(built["committed"], true);
    let step = &built["result"]["steps"][0];
    assert_eq!(step["health"], 11778);
    let values = step["definition_setbacks"].as_array().unwrap();
    assert_eq!(values.len(), 3);
    for (i, e) in lines.iter().enumerate() {
        let row = values.iter().find(|v| v["edge"] == *e).unwrap();
        assert!((row["distance_mm"].as_f64().unwrap() - 3. - i as f64).abs() < 1e-6);
    }
    assert!(volume(c) < initial);
    assert_eq!(c.call("blend", req)["result"]["isError"], true);
}

fn scenario_patch_cylinders(c: &mut Client) {
    let part = c.ok(
        "build_model",
        serde_json::from_str(include_str!("../examples/patch_cylinders.json")).unwrap(),
    );
    let doc = &part["document"]["document_id"];
    let t = |i| json!({"work_surface":i,"body":1});
    let mut args = json!({"source":{"document_id":doc},"target":t(1),"additional":[{"target":t(2)},{"target":t(3)}],"route":{"point_mm":[0,0,8],"normal":[0,0,1]}});
    let first = c.ok("patch_paths", args.clone());
    assert_eq!(first["unresolved_curve_edges"], json!([]), "{first}");
    assert_eq!(
        first["coincident_curve_groups"].as_array().unwrap().len(),
        1,
        "{first}"
    );
    assert_eq!(
        first["coincident_curve_groups"][0]
            .as_array()
            .unwrap()
            .len(),
        2
    );
    assert_eq!(first["route"]["status"], "selected", "{first}");
    assert_eq!(first["route"]["eligible_count"], 2);
    args["source"]["geometry_version"] = first["geometry_version"].clone();
    args["route"]["point_mm"] = json!([14, 0, 8]);
    let outer = c.ok("patch_paths", args.clone());
    assert_eq!(outer["route"]["eligible_count"], 1);
    args["route"]["point_mm"] = json!([14, 0, 0]);
    assert_eq!(
        c.ok("patch_paths", args.clone())["route"]["status"],
        "no_match"
    );
    args["exclude_seams"] = json!(false);
    assert_eq!(
        c.ok("patch_paths", args.clone())["route"]["status"],
        "ambiguous"
    );
    let q = json!({"source":args["source"],"patch":{"name":"CapAnnulus","max_perimeter_mm":177,"rings":[outer["route"]["ring"],first["route"]["ring"]]}});
    let plan = c.ok("patch_plan", q);
    assert_eq!(plan["can_apply"], true, "{plan}");
    let out=c.ok("surface",json!({"document_id":doc,"geometry_version":plan["geometry_version"],"input":plan["surface_input"]}));
    assert_eq!(out["committed"], true);
    let step = &out["result"]["steps"][0];
    assert_eq!(step["created_regions"][0]["body"]["loop_count"], 2);
    assert!((step["total_area_mm2"].as_f64().unwrap() - 336. * std::f64::consts::PI).abs() < 0.001);
    assert_eq!(c.call("patch_paths", args)["result"]["isError"], true);
}

fn scenario_patch_regions(c: &mut Client) {
    let recipe = serde_json::from_str(include_str!("../examples/patch_regions.json")).unwrap();
    let part = c.ok("build_model", recipe);
    let doc = &part["document"]["document_id"];
    let target = |id: i32| json!({"work_surface":id,"body":1});
    let info: Vec<_> = (1..=8)
        .map(|i| {
            c.ok(
                "surface_info",
                json!({"document_id":doc,"target":target(i),"selection":"edges"}),
            )
        })
        .collect();
    let version = &info[0]["geometry_version"];
    let source = json!({"document_id":doc,"geometry_version":version});
    let mut rings = vec![];
    for work in [5, 8, 1, 7, 6] {
        let extra = if work == 1 {
            vec![
                json!({"target":target(4)}),
                json!({"target":target(2)}),
                json!({"target":target(3)}),
            ]
        } else {
            vec![]
        };
        let args = json!({"source":source,"target":target(work),"additional":extra});
        let paths = c.ok("patch_paths", args.clone());
        assert_eq!(paths["truncated"], false);
        assert_eq!(paths["total"], 2, "{paths}");
        let top: Vec<_> = paths["items"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|p| {
                p["ring"]["edges"].as_array().unwrap().iter().all(|member| {
                    let (w, id) = if member.is_number() {
                        (work as usize, member)
                    } else {
                        (
                            member["target"]["work_surface"].as_u64().unwrap() as usize,
                            &member["edge"],
                        )
                    };
                    info[w - 1]["items"].as_array().unwrap().iter().any(|e| {
                        e["index"] == *id && (e["point_mm"][2].as_f64().unwrap() - 8.).abs() < 1e-6
                    })
                })
            })
            .collect();
        assert_eq!(top.len(), 1, "{paths}");
        if work == 1 {
            assert_eq!(paths["cross_body_joints"], 8);
            assert_eq!(paths["coincident_line_groups"].as_array().unwrap().len(), 4);
            assert_eq!(top[0]["body_count"], 4);
            let mut seeded = args;
            seeded["seed_edge"] = top[0]["ring"]["edges"]
                .as_array()
                .unwrap()
                .iter()
                .find(|e| e.is_object())
                .unwrap()
                .clone();
            assert_eq!(c.ok("patch_paths", seeded)["total"], 1);
        }
        rings.push(top[0]["ring"].clone());
    }
    let mut q = json!({"source":source,"patch":{"name":"Panel","rings":rings,"max_perimeter_mm":721,"min_clearance_mm":4.99,"max_plane_deviation_mm":0.001}});
    assert_eq!(c.call("patch_plan", q.clone())["result"]["isError"], true);
    q["patch"]["partition"] = json!(true);
    q["patch"]["additional_names"] = json!(["Tab", "Island"]);
    let plan = c.ok("patch_plan", q.clone());
    assert_eq!(plan["region_count"], 3, "{plan}");
    assert_eq!(plan["hole_count"], 2);
    assert_eq!(plan["outer_ring"], 3);
    assert_eq!(plan["rings"][2]["cross_body_joints"], 4);
    assert_eq!(plan["rings"][3]["depth"], 3);
    assert!((plan["projected_area_mm2"].as_f64().unwrap() - 3600.).abs() < 1e-5);
    let mut bad = plan["surface_input"].clone();
    bad["edit"]["patch"]["additional_names"][0] = json!("Changed");
    let stale = c.call("surface", json!({"document_id":doc,"input":bad}));
    assert!(
        stale["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("Stale multi-loop"),
        "{stale}"
    );
    q["source"] = json!({"document_id":doc});
    let refreshed = c.ok("patch_plan", q);
    let req = json!({"document_id":doc,"geometry_version":refreshed["geometry_version"],"input":refreshed["surface_input"]});
    let out = c.ok("surface", req.clone());
    assert_eq!(out["committed"], true);
    let step = &out["result"]["steps"][0];
    assert_eq!(step["region_count"], 3);
    assert!((step["total_area_mm2"].as_f64().unwrap() - 3600.).abs() < 0.001);
    for (i, (name, loops, area)) in [("Panel", 2, 2400.), ("Tab", 1, 400.), ("Island", 2, 800.)]
        .into_iter()
        .enumerate()
    {
        let r = &step["created_regions"][i];
        assert_eq!(r["feature"], name);
        assert_eq!(r["health"], 11778);
        assert_eq!(r["body"]["loop_count"], loops);
        assert!((r["body"]["area_mm2"].as_f64().unwrap() - area).abs() < 0.001);
    }
    assert_eq!(c.call("surface", req)["result"]["isError"], true);
}

#[test]
#[ignore = "Requires 2023 Apprentice and Web samples"]
fn native_plane_routing() {
    let mut c = Client::new();
    let mut q = json!({"source":web_source("my_part1.ipt"),"target":{"body":1},"edges":(1..=12).collect::<Vec<_>>(),"route":{"point_mm":[0,0,-25.4],"normal":[0,0,-2]}});
    let r = c.ok("patch_paths", q.clone());
    assert_eq!(r["total"], 1, "{r}");
    assert_eq!(r["route"]["off_plane_edges"].as_array().unwrap().len(), 8);
    assert_eq!(r["route"]["status"], "selected");
    assert_eq!(r["route"]["ring"], r["items"][0]["ring"]);
    let candidate = &r["route"]["candidates"][0];
    assert!((candidate["perimeter_mm"].as_f64().unwrap() - 203.2).abs() < 1e-8);
    assert!((candidate["projected_area_mm2"].as_f64().unwrap() - 2580.64).abs() < 1e-8);
    q["route"]["point_mm"] = json!([25.4, 0, -25.4]);
    let edge = c.ok("patch_paths", q.clone());
    assert_eq!(edge["route"]["status"], "needs_review");
    assert!(edge["route"]["ring"].is_null());
    q["route"]["point_mm"] = json!([27, 0, -25.4]);
    assert_eq!(
        c.ok("patch_paths", q.clone())["route"]["status"],
        "no_match"
    );
    q["route"]["point_mm"] = json!([0, 0, 0]);
    q["route"]["plane_tolerance_mm"] = json!(50);
    q["limit"] = json!(1);
    assert_eq!(
        c.ok("patch_paths", q.clone())["route"]["status"],
        "incomplete_search"
    );
    q["limit"] = json!(128);
    assert_eq!(c.ok("patch_paths", q)["route"]["status"], "ambiguous");
}
#[test]
fn invalid_route_parameters() {
    let mut c = Client::new();
    for (key, v, why) in [
        ("point_mm", json!([0, 0, 1e8]), "Coordinates"),
        ("normal", json!([0, 0, 0]), "Zero direction"),
        ("min_clearance_mm", json!(-1), "min_clearance_mm"),
        ("plane_tolerance_mm", json!(0), "plane_tolerance_mm"),
        ("tie_mm", json!(-0.1), "tie_mm"),
        ("chord_error_mm", json!(12), "chord_error_mm"),
    ] {
        let mut q = json!({"source":{"path":"C:/missing.ipt"},"target":{"body":1},"route":{"point_mm":[0,0,0],"normal":[0,1,0]}});
        q["route"][key] = v;
        let r = c.call("patch_paths", q);
        assert!(
            r["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains(why),
            "{r}"
        );
    }
}

#[test]
fn patch_network_guards() {
    let mut c = Client::new();
    let target = |w| json!({"work_surface":w,"body":1});
    let ring = json!({"target":target(1),"edges":[1,{"target":target(2),"edge":1},{"target":target(3),"edge":1}]});
    let mut patch = json!({"name":"Top","rings":[ring,{"target":target(4),"edges":[1]}],"partition":true,"additional_names":["Side"],"max_perimeter_mm":100});
    let step = |p: &Value| json!([{"op":"surface","input":{"edit":{"action":"multi_patch","patch":p,"fingerprint":"a".repeat(64)}}}]);
    assert_eq!(
        c.ok(
            "validate_model",
            json!({"document_id":"existing","steps":step(&patch)})
        )["valid"],
        true
    );
    for (key, v, reason) in [
        ("partition", json!(false), "requires partition"),
        ("additional_names", json!(["TOP"]), "Duplicate region"),
        ("additional_names", json!(["One", "Two"]), "Too many"),
        ("additional_names", Value::Null, "additional_names"),
    ] {
        let mut bad = patch.clone();
        bad[key] = v;
        rejected(&mut c, step(&bad), reason);
    }
    patch["rings"][1]["target"] = target(3);
    rejected(&mut c, step(&patch), "Duplicate patch edge");
    for (extra, reason) in [
        (json!([{"target":target(1)}]), "Duplicate patch body"),
        (
            json!([{"target":target(2),"edges":[2,2]}]),
            "Duplicate index",
        ),
        (json!([{"target":target(0)}]), "Indices start"),
    ] {
        let r = c.call(
            "patch_paths",
            json!({"source":{"path":"C:/missing.ipt"},"target":target(1),"additional":extra}),
        );
        assert!(
            r["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains(reason),
            "{r}"
        );
    }
}

fn scenario_multi_patch(c: &mut Client) {
    let recipe = serde_json::from_str(include_str!("../examples/patch_rings.json")).unwrap();
    let part = c.ok("build_model", recipe);
    let doc = &part["document"]["document_id"];
    let mut rings = vec![];
    for work in [2, 1, 3] {
        let target = json!({"work_surface":work,"body":1});
        let geo = c.ok(
            "surface_info",
            json!({"document_id":doc,"target":target,"selection":"edges"}),
        );
        let paths=c.ok("patch_paths",json!({"source":{"document_id":doc,"geometry_version":geo["geometry_version"]},"target":target}));
        assert_eq!(paths["truncated"], false);
        assert_eq!(paths["total"], 2, "{paths}");
        let top: Vec<_> = paths["items"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|p| {
                p["ring"]["edges"].as_array().unwrap().iter().all(|id| {
                    geo["items"].as_array().unwrap().iter().any(|e| {
                        e["index"] == *id && (e["point_mm"][2].as_f64().unwrap() - 8.).abs() < 1e-6
                    })
                })
            })
            .collect();
        assert_eq!(top.len(), 1, "{paths} {geo}");
        rings.push(top[0]["ring"].clone());
    }
    let query = json!({"source":{"document_id":doc},"patch":{"name":"VentCover","rings":rings,"max_perimeter_mm":340,"min_clearance_mm":10,"max_plane_deviation_mm":0.001}});
    let preview = c.ok("patch_plan", query.clone());
    assert_eq!(preview["outer_ring"], 2, "{preview}");
    assert_eq!(preview["hole_count"], 2);
    assert_eq!(preview["can_apply"], true);
    let mut edited = preview["surface_input"].clone();
    edited["edit"]["patch"]["name"] = json!("Incorrect");
    let bad = c.call("surface", json!({"document_id":doc,"input":edited}));
    assert!(
        bad["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("Stale multi-loop"),
        "{bad}"
    );
    let plan = c.ok("patch_plan", query);
    let req = json!({"document_id":doc,"geometry_version":plan["geometry_version"],"input":plan["surface_input"]});
    let out = c.ok("surface", req.clone());
    assert_eq!(out["committed"], true);
    let step = &out["result"]["steps"][0];
    assert_eq!(step["health"], 11778);
    let body = &step["body"];
    assert_eq!(body["loop_count"], 3);
    assert!(
        (body["area_mm2"].as_f64().unwrap() - (2960. - 25. * std::f64::consts::PI)).abs() < 0.001,
        "{body}"
    );
    assert!(body["max_boundary_sample_error_mm"].as_f64().unwrap() < 1e-5);
    assert!(body["max_reverse_sample_error_mm"].as_f64().unwrap() < 1e-5);
    assert_eq!(c.call("surface", req)["result"]["isError"], true);
}

#[test]
fn patch_ring_guards() {
    let mut c = Client::new();
    let ring = |id| json!({"target":{"body":1,"work_surface":id},"edges":[1,2,3,4]});
    let patch = json!({"name":"Lid","rings":[ring(1),ring(2)],"max_perimeter_mm":400});
    let step = |spec: &Value, key: &str| json!([{"op":"surface","input":{"edit":{"action":"multi_patch","patch":spec,"fingerprint":key}}}]);
    let fp = "b".repeat(64);
    assert_eq!(
        c.ok(
            "validate_model",
            json!({"document_id":"part","steps":step(&patch,&fp)})
        )["valid"],
        true
    );
    rejected(&mut c, step(&patch, "bad"), "fingerprint");
    for (field, value, why) in [
        ("outer_ring", json!(0), "outer_ring"),
        ("outer_ring", json!(3), "outer_ring"),
        ("rings", json!([]), "1..9"),
        ("rings", json!([ring(1), ring(1)]), "Duplicate patch edge"),
        (
            "rings",
            json!((1..=10).map(ring).collect::<Vec<_>>()),
            "1..9",
        ),
        ("rings", json!([ring(0)]), "Indices start"),
        ("max_perimeter_mm", json!(0), "max_perimeter_mm"),
        (
            "max_plane_deviation_mm",
            json!(-1),
            "max_plane_deviation_mm",
        ),
        ("chord_error_mm", json!(99), "chord_error_mm"),
        ("min_clearance_mm", json!(-1), "min_clearance_mm"),
    ] {
        let mut bad = patch.clone();
        bad[field] = value;
        rejected(&mut c, step(&bad, &fp), why);
        let r = c.call(
            "patch_plan",
            json!({"source":{"path":"C:/missing.ipt"},"patch":bad}),
        );
        assert!(
            r["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains(why),
            "{r}"
        );
    }
}
#[test]
#[ignore = "Requires 2023 Apprentice and installed sample IPTs"]
fn native_multi_loop_patch() {
    let mut c = Client::new();
    let src = web_source("bevel_gear-1.ipt");
    let ring = |id| json!({"target":{"body":1},"edges":[id]});
    let mut patch = json!({"name":"Annulus","rings":[ring(3),ring(1)],"max_perimeter_mm":200,"min_clearance_mm":14,"max_plane_deviation_mm":0.001});
    let r = c.ok("patch_plan", json!({"source":src,"patch":patch}));
    assert_eq!(r["outer_ring"], 2);
    assert_eq!(r["hole_count"], 1);
    assert_eq!(r["can_apply"], false);
    assert!(r["surface_input"].is_null());
    assert_eq!(r["fingerprint"].as_str().unwrap().len(), 64);
    assert!(r["projected_clearance_lower_mm"].as_f64().unwrap() > 14.);
    assert!((r["projected_area_mm2"].as_f64().unwrap() - 1194.).abs() < 1.);
    for (k, v) in [
        ("outer_ring", json!(1)),
        ("max_perimeter_mm", json!(140)),
        ("min_clearance_mm", json!(15)),
        ("rings", json!([ring(2), ring(3)])),
    ] {
        let mut bad = patch.clone();
        bad[k] = v;
        assert_eq!(
            c.call("patch_plan", json!({"source":src,"patch":bad}))["result"]["isError"],
            true
        );
    }
    patch["rings"] = json!([ring(1), ring(3)]);
    let reverse = c.ok("patch_plan", json!({"source":src,"patch":patch}));
    assert_eq!(reverse["outer_ring"], 1);
    assert_eq!(reverse["projected_area_mm2"], r["projected_area_mm2"]);
    let cube = web_source("my_part1.ipt");
    let args = json!({"source":cube,"target":{"body":1},"edges":(1..=12).collect::<Vec<_>>()});
    let graph = c.ok("patch_paths", args.clone());
    assert_eq!(graph["total"], 28);
    assert_eq!(graph["truncated"], false);
    assert_eq!(graph["branch_edge_groups"].as_array().unwrap().len(), 8);
    let mut small = args;
    small["limit"] = json!(3);
    let clipped = c.ok("patch_paths", small);
    assert_eq!(clipped["truncated"], true);
    assert_eq!(clipped["stopped_by"], "limit");
}

fn scenario_caps(c: &mut Client) {
    let recipe = serde_json::from_str(include_str!("../examples/cap_plate.json")).unwrap();
    let part = c.ok("build_model", recipe);
    let doc = &part["document"]["document_id"];
    let faces = c.ok(
        "surface_info",
        json!({"document_id":doc,"target":{"body":1},"selection":"faces"}),
    );
    let top = faces["items"]
        .as_array()
        .unwrap()
        .iter()
        .find(|f| {
            f["type"] == "plane"
                && (f["point_mm"][2].as_f64().unwrap() - 5.).abs() < 1e-6
                && f["area_mm2"].as_f64().unwrap() > 2800.
        })
        .expect("Plate top");
    let copied=c.ok("surface",json!({"document_id":doc,"geometry_version":faces["geometry_version"],"input":{"edit":{"action":"offset","name":"OpenSheet","target":{"body":1},"faces":[top["index"]],"distance_mm":2,"direction":"positive","chain":false}}}));
    assert_eq!(copied["committed"], true);
    let query = |name: &str, limit: f64| json!({"source":{"document_id":doc},"cap":{"name":name,"target":{"work_surface":1,"body":1},"max_perimeter_mm":limit,"chord_error_mm":0.005}});
    let pre = c.ok("cap_plan", query("RoundCap", 40.));
    assert_eq!(pre["outer_face_loops"], 1, "{pre}");
    assert_eq!(pre["total"], 2);
    assert_eq!(pre["rejected"], json!([]));
    let select = |r: &Value, short: bool| {
        r["items"]
            .as_array()
            .unwrap()
            .iter()
            .find(|i| (i["perimeter_mm"].as_f64().unwrap() < 40.) == short)
            .unwrap()
            .clone()
    };
    let small = select(&pre, true);
    assert_eq!(small["can_apply"], true, "{small}");
    assert_eq!(select(&pre, false)["can_apply"], false);
    let mut edited = small["surface_input"].clone();
    edited["edit"]["cap"]["continuity"] = json!("g1");
    let failure = c.call("surface", json!({"document_id":doc,"input":edited}));
    assert!(
        failure["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("Stale cap"),
        "{failure}"
    );
    for (name, small, area) in [
        ("RoundCap", true, 25. * std::f64::consts::PI),
        ("WindowCap", false, 240.),
    ] {
        let plan = c.ok("cap_plan", query(name, 70.));
        let item = select(&plan, small);
        assert_eq!(item["can_apply"], true, "{item}");
        let req = json!({"document_id":doc,"geometry_version":plan["geometry_version"],"input":item["surface_input"]});
        let out = c.ok("surface", req.clone());
        let step = &out["result"]["steps"][0];
        assert_eq!(step["health"], 11778, "{out}");
        assert_eq!(step["continuity"], "g0");
        let body = &step["body"];
        assert!(
            (body["area_mm2"].as_f64().unwrap() - area).abs() < 0.001,
            "{body}"
        );
        assert!(body["max_reverse_sample_error_mm"].as_f64().unwrap() < 1e-5);
        assert!(body["max_boundary_sample_error_mm"].as_f64().unwrap() < 1e-5);
        assert_eq!(c.call("surface", req)["result"]["isError"], true);
    }
}

#[test]
fn cap_input_guards() {
    let mut c = Client::new();
    let cap = json!({"name":"Close","target":{"work_surface":1,"body":1},"seed_edge":1,"max_perimeter_mm":100});
    let make = |spec: &Value, key: &str| json!([{"op":"surface","input":{"edit":{"action":"cap","cap":spec,"fingerprint":key}}}]);
    let fp = "b".repeat(64);
    for quality in ["g0", "g1", "g2"] {
        let mut b = cap.clone();
        b["continuity"] = json!(quality);
        assert_eq!(
            c.ok(
                "validate_model",
                json!({"document_id":"existing","steps":make(&b,&fp)})
            )["valid"],
            true
        );
    }
    rejected(&mut c, make(&cap, "dummy"), "fingerprint");
    for (key, v, why) in [
        ("seed_edge", Value::Null, "seed_edge"),
        ("name", json!(" "), "Invalid name"),
        ("face", json!(0), "Indices start"),
        ("seed_edge", json!(0), "Indices start"),
        ("chord_error_mm", json!(0), "chord_error_mm"),
        ("max_perimeter_mm", json!(0), "max_perimeter_mm"),
    ] {
        let mut b = cap.clone();
        b[key] = v;
        rejected(&mut c, make(&b, &fp), why);
    }
    let mut b = cap.clone();
    b["confirm_rim"] = json!(true);
    b["face"] = json!(1);
    rejected(&mut c, make(&b, &fp), "confirm_rim");
    let r = c.call(
        "cap_plan",
        json!({"source":{"path":"C:/missing.ipt"},"cap":b}),
    );
    assert!(
        r["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("confirm_rim")
    );
}

fn scenario_bridge_patch(c: &mut Client) {
    let recipe = serde_json::from_str(include_str!("../examples/bridge_sheets.json")).unwrap();
    let part = c.ok("build_model", recipe);
    let doc = &part["document"]["document_id"];
    let rail = |c: &mut Client, work: i32, x: f64| {
        let target = json!({"work_surface":work,"body":1});
        let r = c.ok(
            "surface_info",
            json!({"document_id":doc,"target":target,"selection":"edges"}),
        );
        let edges = r["items"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|e| {
                e["adjacent_faces"] == 1
                    && ["start_mm", "end_mm"]
                        .iter()
                        .all(|k| e[*k][0].as_f64().is_some_and(|v| (v - x).abs() < 1e-6))
            })
            .collect::<Vec<_>>();
        assert_eq!(edges.len(), 1, "{r}");
        json!([{"target":target,"edge":edges[0]["index"]}])
    };
    let left = rail(c, 1, 20.);
    let right = rail(c, 2, 26.);
    let plan = json!({"source":{"document_id":doc},"bridge":{"name":"FillGap","first":left,"second":right,"max_span_mm":6.01}});
    let preview = c.ok("bridge_plan", plan.clone());
    assert_eq!(preview["can_apply"], true, "{preview}");
    assert_eq!(preview["connector_count"], 2);
    assert!((preview["projected_area_mm2"].as_f64().unwrap() - 72.).abs() < 1e-5);
    let mut edited = preview["surface_input"].clone();
    edited["edit"]["bridge"]["name"] = json!("ChangedName");
    let bad = c.call("surface", json!({"document_id":doc,"input":edited}));
    assert!(
        bad["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("Stale bridge"),
        "{bad}"
    );
    let refreshed = c.ok("bridge_plan", plan.clone());
    let req = json!({"document_id":doc,"geometry_version":refreshed["geometry_version"],"input":refreshed["surface_input"]});
    let out = c.ok("surface", req.clone());
    assert_eq!(out["committed"], true);
    let row = &out["result"]["steps"][0];
    assert_eq!(row["health"], 11778);
    assert_eq!(row["helper_sketch"], "FillGap_Links");
    assert_eq!(row["body"]["boundary_edges"], 4);
    assert_eq!(row["body"]["reverse_boundary_samples"], 20);
    assert!(row["body"]["max_reverse_sample_error_mm"].as_f64().unwrap() < 1e-5);
    assert!(row["body"]["verified_points"].as_u64().unwrap() >= 4);
    assert!(
        row["body"]["max_boundary_sample_error_mm"]
            .as_f64()
            .unwrap()
            < 1e-5
    );
    assert!((row["body"]["area_mm2"].as_f64().unwrap() - 72.).abs() < 0.001);
    assert_eq!(c.call("surface", req)["result"]["isError"], true);
}

#[test]
fn bridge_recipe_guards() {
    let mut c = Client::new();
    let side = |id| json!([{"target":{"work_surface":id,"body":1},"edge":1}]);
    let bridge = json!({"name":"Gap","first":side(1),"second":side(2),"max_span_mm":10.});
    let step = |b: &Value, fp: &str| json!([{"op":"surface","input":{"edit":{"action":"bridge","bridge":b,"fingerprint":fp}}}]);
    let key = "f".repeat(64);
    assert_eq!(
        c.ok(
            "validate_model",
            json!({"document_id":"existing","steps":step(&bridge,&key)})
        )["valid"],
        true
    );
    rejected(&mut c, step(&bridge, "bad"), "fingerprint");
    for (field, value, why) in [
        ("name", json!(" "), "Invalid name"),
        ("first", json!([]), "1..16"),
        ("first", side(2), "Repeated bridge edge"),
        ("second", side(0), "Indices start"),
        (
            "first",
            json!(
                (1..=17)
                    .map(|i| json!({"target":{"body":1},"edge":i}))
                    .collect::<Vec<_>>()
            ),
            "1..16",
        ),
        ("max_span_mm", json!(-1), "max_span_mm"),
        ("chord_error_mm", json!(0), "chord_error_mm"),
    ] {
        let mut bad = bridge.clone();
        bad[field] = value;
        rejected(&mut c, step(&bad, &key), why);
        let r = c.call(
            "bridge_plan",
            json!({"source":{"path":"C:\\missing.ipt"},"bridge":bad}),
        );
        assert!(
            r["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains(why),
            "{r}"
        );
    }
}

fn scenario_matched_seams(c: &mut Client) {
    let part = c.ok(
        "build_model",
        serde_json::from_str(include_str!("../examples/staggered_seams.json")).unwrap(),
    );
    let doc = &part["document"]["document_id"];
    let groups = |ws: &[i32]| {
        ws.iter()
            .map(|w| json!({"target":{"work_surface":w,"body":1}}))
            .collect::<Vec<_>>()
    };
    let query = json!({"source":{"document_id":doc},"first":groups(&[2,1]),"second":groups(&[4,5,3]),
        "tolerance_mm":0.01,"margin_mm":0.001,"max_error_mm":0.0005,"stitch_name":"StaggeredJoin"});
    let r = c.ok("match_seams", query.clone());
    assert_eq!(r["stitch_blockers"], json!([]), "{r}");
    assert_eq!(r["matches"].as_array().unwrap().len(), 1);
    let row = &r["matches"][0];
    for (name, n) in [("first_edge", 2), ("second_edge", 3)] {
        assert_eq!(row[name].as_array().unwrap().len(), n);
    }
    let verify=c.ok("edge_gap",json!({"source":{"document_id":doc,"geometry_version":r["geometry_version"]},
        "first":query["first"][0]["target"],"second":query["second"][0]["target"],
        "first_edge":row["first_edge"],"second_edge":row["second_edge"],"max_error_mm":0.0005,"tolerance_mm":0.009}));
    assert_eq!(verify["tolerance_status"], "within");
    assert!(verify["bounds_mm"][1].as_f64().unwrap() < 1e-6);
    let req = json!({"document_id":doc,"geometry_version":r["geometry_version"],"input":r["stitch_input"]});
    let out = c.ok("surface", req.clone());
    assert_eq!(out["committed"], true);
    let joined = &out["result"]["steps"][0];
    assert_eq!(joined["solid"], false);
    assert!((joined["tolerance_used_mm"].as_f64().unwrap() - 0.001).abs() < 1e-6);
    let surfaces = c.ok("surface_info", json!({"document_id":doc}));
    let mut totals = vec![];
    for item in surfaces["items"].as_array().unwrap() {
        if item["suppressed"] == true || item["bodies"] != 1 {
            continue;
        }
        let faces=c.ok("surface_info",json!({"document_id":doc,"target":{"work_surface":item["index"],"body":1},"selection":"faces"}));
        totals.push(
            faces["items"]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v["area_mm2"].as_f64().unwrap())
                .sum::<f64>(),
        );
    }
    assert!(
        totals.iter().any(|area| (area - 600.).abs() < 0.001),
        "{totals:?}"
    );
    let stale = c.call("surface", req);
    assert_eq!(stale["result"]["isError"], true);
}

#[test]
fn seam_matching_guards() {
    let mut c = Client::new();
    let base = json!({"source":{"path":"C:\\missing.ipt"},"first":[{"target":{"body":1},"edges":[1,2]}],"second":[{"target":{"body":1},"edges":[3]}],"max_error_mm":0.001,"tolerance_mm":0.01});
    for (name, value, why) in [
        ("first", json!([]), "1..16 bodies"),
        (
            "second",
            json!([{"target":{"body":1}}]),
            "disjoint explicit",
        ),
        (
            "second",
            json!([{"target":{"body":1},"edges":[1,4]}]),
            "Repeated seam edge",
        ),
        (
            "second",
            json!([{"target":{"body":2},"edges":[1,1]}]),
            "Duplicate index",
        ),
        (
            "second",
            json!([{"target":{"body":2},"edges":[0]}]),
            "Indices start",
        ),
        (
            "first",
            json!([{"target":{"body":1},"edges":[1]},{"target":{"body":1},"edges":[2]}]),
            "only once",
        ),
        (
            "first",
            json!([{"target":{"body":1},"edges":(1..=65).collect::<Vec<_>>()}]),
            "up to 64",
        ),
        ("max_error_mm", json!(0.02), "gap precision"),
        ("margin_mm", json!(0.03), "gap margin"),
        ("max_edges", json!(17), "members per path"),
        ("tolerance_mm", json!(0), "tolerance_mm"),
        ("stitch_name", json!("  "), "Invalid name"),
    ] {
        let mut q = base.clone();
        q[name] = value;
        let bad = c.call("match_seams", q);
        assert!(
            bad["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains(why),
            "{bad}"
        );
    }
}

fn scenario_split_seam(c: &mut Client) {
    let part = c.ok(
        "build_model",
        serde_json::from_str(include_str!("../examples/split_seam.json")).unwrap(),
    );
    let doc = &part["document"]["document_id"];
    let mut q = json!({"source":{"document_id":doc},"first":{"work_surface":1,"body":1},"second":{"work_surface":2,"body":1},"tolerance_mm":0.01,"chain_search":{"max_edges":2,"additional_second":[{"work_surface":3,"body":1}]}});
    let screen = c.ok("surface_gaps", q.clone());
    let rows = screen["chain_search"]["candidates"].as_array().unwrap();
    assert_eq!(rows.len(), 1, "{screen}");
    let row = &rows[0];
    q.as_object_mut().unwrap().remove("chain_search");
    q["source"]["geometry_version"] = screen["geometry_version"].clone();
    q["first_edge"] = row["first_edge"].clone();
    q["second_edge"] = row["second_edge"].clone();
    q["max_error_mm"] = json!(0.0005);
    let r = c.ok("edge_gap", q);
    assert_eq!(r["tolerance_status"], "within", "{r}");
    assert!(r["bounds_mm"][1].as_f64().unwrap() < 1e-6);
    let mut edit = auto_stitch();
    edit["work_surfaces"] = json!([1, 2, 3]);
    edit["fit"]["seams"] = json!([row["fit_seam"]]);
    let out = c.ok(
        "surface",
        json!({"document_id":doc,"geometry_version":r["geometry_version"],"input":{"edit":edit}}),
    );
    assert_eq!(out["committed"], true);
    let joined = &out["result"]["steps"][0];
    assert_eq!(joined["solid"], false);
    assert_eq!(
        joined["seams"][0]["measurement"]["tolerance_status"],
        "within"
    );
    assert!((joined["tolerance_used_mm"].as_f64().unwrap() - 0.001).abs() < 1e-6);
}

#[test]
fn fitted_seams() {
    let mut c = Client::new();
    let mut recipe = sheet_pair();
    let mut edit = auto_stitch();
    let steps = |edit: &Value| json!([{"op":"surface","input":{"edit":edit}}]);
    recipe["steps"]
        .as_array_mut()
        .unwrap()
        .push(steps(&edit)[0].clone());
    assert_eq!(c.ok("validate_model", recipe)["valid"], true);
    edit["fit"]["margin_mm"] = json!(0.02);
    rejected(&mut c, steps(&edit), "positive margin");
    let mut edit = auto_stitch();
    edit["keep_surface"] = json!(true);
    edit["fit"]["require_solid"] = json!(true);
    rejected(&mut c, steps(&edit), "require a solid");
    let mut edit = auto_stitch();
    for (seams, why) in [
        (json!([[[1, 2], [1, 3]]]), "two different"),
        (json!([[[1, 2], [2, 3]], [[2, 3], [1, 4]]]), "Repeated seam"),
        (json!([[[1, 2], [3, 1]]]), "Unlisted"),
        (json!([]), "1..12"),
    ] {
        edit["fit"]["seams"] = seams;
        rejected(&mut c, steps(&edit), why);
    }
    edit["work_surfaces"] = json!([1, 2, 3, 4]);
    edit["fit"]["seams"] = json!([[[1, 1], [2, 1]], [[3, 1], [4, 1]]]);
    rejected(&mut c, steps(&edit), "connect all");
    edit["fit"]["seams"]
        .as_array_mut()
        .unwrap()
        .push(json!([[2, 2], [3, 2]]));
    assert_eq!(
        c.ok("validate_model", json!({"steps":steps(&edit)}))["valid"],
        true
    );
}

#[test]
fn spatial_rank_and_completion() {
    let mut c = Client::new();
    let mut recipe: Value =
        serde_json::from_str(include_str!("../examples/spatial_frame.json")).unwrap();
    let net = &mut recipe["steps"][0]["input"]["network"];
    let r = c.ok("spatial_dof", net.clone());
    assert_eq!(r["rank_gains"], json!([3, 2]));
    assert_eq!(r["degrees_of_freedom"], 7);
    assert_eq!(
        r["mobile"][0],
        json!({"point":2,"x":true,"y":false,"z":false})
    );
    assert_eq!(r["suggestions"].as_array().unwrap().len(), 5);
    net["constraints"]
        .as_array_mut()
        .unwrap()
        .extend(r["suggestions"].as_array().unwrap().clone());
    let done = c.ok("spatial_dof", net.clone());
    assert_eq!(done["degrees_of_freedom"], 0);
    assert_eq!(done["dependent_constraints"], json!([]));
    assert!(done["unit_motion"].is_null());
    net["constraints"]
        .as_array_mut()
        .unwrap()
        .push(json!({"kind":"distance","points":[1,2]}));
    assert_eq!(
        c.ok("spatial_dof", net.clone())["dependent_constraints"],
        json!([8])
    );
    rejected(&mut c, recipe["steps"].clone(), "Dependent");
    let z=c.ok("spatial_dof",json!({"points_mm":[[1,2,3],[5,2,3]],"lines":[[1,2]],"constraints":[{"kind":"parallel_xy","line":1},{"kind":"along_x","line":1}]}));
    assert_eq!(z["rank_gains"], json!([1, 1]));
    assert_eq!(z["dependent_constraints"], json!([2]));
    assert_eq!(z["degrees_of_freedom"], 4);
    let mut free = json!({"points_mm":[[0,0,0],[3,4,0],[3,4,12]],"lines":[[1,2],[2,3]],"constraints":[{"kind":"ground","point":1},{"kind":"length","line":1},{"kind":"perpendicular","lines":[1,2]}]});
    let v = c.ok("spatial_dof", free.clone());
    assert_eq!(v["degrees_of_freedom"], 4);
    let motion: Vec<[f64; 3]> = serde_json::from_value(v["unit_motion"].clone()).unwrap();
    assert!(motion[0].iter().all(|n| n.abs() < 1e-8));
    assert!((motion[1][0] * 3. + motion[1][1] * 4.).abs() < 1e-8);
    free["constraints"]
        .as_array_mut()
        .unwrap()
        .extend(v["suggestions"].as_array().unwrap().clone());
    assert_eq!(c.ok("spatial_dof", free)["degrees_of_freedom"], 0);
}
#[test]
fn spatial_rules() {
    let mut c = Client::new();
    let mut net = json!({"points_mm":[[1,2,3],[5,2,3],[3,2,3],[11,2,3],[7,2,3],[1,2,7],[1,3,0]],
        "lines":[[1,2],[4,5],[1,6],[7,6]]});
    for (rule, n) in [
        (json!({"kind":"ground_line","line":1}), 6),
        (json!({"kind":"parallel","lines":[1,2]}), 2),
        (json!({"kind":"collinear","lines":[1,2]}), 4),
        (json!({"kind":"equal_length","lines":[1,2]}), 1),
        (json!({"kind":"midpoint","point":3,"line":1}), 3),
        (json!({"kind":"on_line","point":3,"line":1}), 2),
        (json!({"kind":"angle","lines":[1,3]}), 1),
        (json!({"kind":"distance_x","point":1}), 1),
        (json!({"kind":"distance_y","point":1}), 1),
        (json!({"kind":"distance_z","point":1}), 1),
        (json!({"kind":"parallel_yz","line":3}), 1),
        (json!({"kind":"parallel_xz","line":1}), 1),
        (json!({"kind":"along_z","line":3}), 2),
    ] {
        net["constraints"] = json!([rule]);
        let r = c.ok("spatial_dof", net.clone());
        assert_eq!(r["rank"], n, "{rule} {r}");
    }
    for bad in [
        json!({"kind":"angle","lines":[1,4]}),
        json!({"kind":"distance_z","point":7}),
        json!({"kind":"along_y","line":1}),
        json!({"kind":"midpoint","line":1,"point":4}),
        json!({"kind":"length","line":0}),
        json!({"kind":"on_line","line":1,"point":6}),
        json!({"kind":"perpendicular","lines":[2,1]}),
        json!({"kind":"angle","lines":[1,2]}),
        json!({"kind":"distance","points":[1,99]}),
    ] {
        net["constraints"] = json!([bad]);
        let err = c.call("spatial_dof", net.clone());
        assert_eq!(err["result"]["isError"], true, "{err}");
    }
    for bad in [
        json!({"points_mm":[[0,0,0],[0,0,0]],"lines":[]}),
        json!({"points_mm":[[1,1,1],[1,2,3]],"lines":[[1,2],[2,1]]}),
        json!({"points_mm":[[1,2,3]],"lines":[[1,2]]}),
    ] {
        assert_eq!(c.call("spatial_dof", bad)["result"]["isError"], true);
    }
}

#[test]
#[ignore = "Requires 2023 Apprentice and Web sample models"]
fn blend_diagnostics() {
    let mut c = Client::new();
    let mut req = json!({"source":web_source("my_part1.ipt"),"blend":{
        "name":"AllRounds","body":1,"chain":false,"shape":{"kind":"round",
            "groups":[{"kind":"variable","edges":[1],"start_mm":5.,"end_mm":9.,
                "stations":[{"edge":1,"fraction":0.4,"radius_mm":48.}]},
                {"kind":"constant","edges":(2..=12).collect::<Vec<_>>(),"radius_mm":4.}],
            "setbacks":(1..=8).map(|i|json!({"vertex":i,"distance_mm":26.})).collect::<Vec<_>>()
    }}});
    let r = c.ok("blend_screen", req.clone());
    assert_eq!(r["groups"][0]["control_range_mm"], json!([5., 48.]));
    assert_eq!(r["corners"].as_array().unwrap().len(), 8);
    for corner in r["corners"].as_array().unwrap() {
        assert_eq!(corner["incident_count"], 3);
    }
    assert_eq!(
        r["setback_overrun_edges"].as_array().unwrap().len(),
        12,
        "{r}"
    );
    assert_eq!(r["setbacks_below_three_edges"], json!([]));
    assert_eq!(r["support_risk_edges"].as_array().unwrap().len(), 3);
    for e in r["edges"].as_array().unwrap() {
        assert!((e["remaining_length_mm"].as_f64().unwrap() + 1.2).abs() < 1e-6);
    }
    for s in r["edges"][0]["supports"].as_array().unwrap() {
        let m = &s["clearance_range_mm"];
        assert!((m[0].as_f64().unwrap() + 1.2).abs() < 1e-6);
        assert!((m[1].as_f64().unwrap() - 41.8).abs() < 1e-6);
    }
    req["blend"]["shape"]["groups"]
        .as_array_mut()
        .unwrap()
        .truncate(1);
    let r = c.ok("blend_screen", req.clone());
    assert_eq!(r["setbacks_below_three_edges"].as_array().unwrap().len(), 8);
    req["source"] = web_source("scissor_spring-1.ipt");
    req["blend"]["chain"] = json!(true);
    req["blend"]["shape"] = json!({"kind":"round","groups":[
        {"kind":"constant","edges":[1],"radius_mm":0.25},
        {"kind":"constant","edges":[5],"radius_mm":0.75}]});
    let chain = c.ok("blend_screen", req.clone());
    assert_eq!(chain["edges"].as_array().unwrap().len(), 9, "{chain}");
    assert_eq!(chain["chain_overlap_edges"].as_array().unwrap().len(), 9);
    assert_eq!(
        chain["groups"][1]["added_by_chain"]
            .as_array()
            .unwrap()
            .len(),
        8
    );
    req["blend"]["chain"] = json!(false);
    let no_chain = c.ok("blend_screen", req);
    assert_eq!(no_chain["edges"].as_array().unwrap().len(), 2);
    assert_eq!(no_chain["chain_overlap_edges"], json!([]));
}

fn file_digest(data: &[u8]) -> String {
    use sha2::{Digest, Sha256};
    use std::fmt::Write as _;
    let mut out = String::new();
    for b in Sha256::digest(data) {
        write!(&mut out, "{b:02x}").unwrap();
    }
    out
}
fn design_file(path: &std::path::Path, rows: &[[&str; 5]]) {
    let mut book = rust_xlsxwriter::Workbook::new();
    let sheet = book.add_worksheet();
    sheet.set_name("Parameters").unwrap();
    let heading = ["Parameter", "Expected", "Units", "Standard", "Large"];
    for (i, r) in std::iter::once(&heading).chain(rows).enumerate() {
        for (j, v) in r.iter().enumerate() {
            sheet.write_string(i as u32, j as u16, *v).unwrap();
        }
    }
    book.save(path).unwrap();
}
#[test]
fn design_snapshot_merge() {
    use calamine::{Reader, Xlsx, open_workbook};
    let tmp = tempfile::tempdir().unwrap();
    let mut c = Client::with_keys(Some(tmp.path()));
    let file = tmp.path().join("table.xlsx");
    let source = tmp.path().join("model.json");
    let rows = [
        ["寬度", "25 mm", "mm", "25 mm", "80 mm"],
        ["Height", "10 mm", "mm", "15 mm", "40 mm"],
        ["Depth", "30 mm", "mm", "50 mm", "60 mm"],
        ["Web", "4 mm", "mm", "6 mm", "7 mm"],
        ["Ratio", "2", "ul", "2", "3"],
    ];
    design_file(&file, &rows);
    let original = std::fs::read(&file).unwrap();
    let model = json!({"document_id":"part-map","parameters":[
        {"name":"Web","units":"mm","expression":"6 mm"},
        {"name":"Height","units":"mm","expression":"10 mm"},
        {"name":"寬度","units":"mm","expression":"35 mm"},
        {"name":"Depth","units":"mm","expression":"45 mm"},
        {"name":"Ratio","units":"ul","expression":"2"}
    ]});
    let data = serde_json::to_vec_pretty(&model).unwrap();
    std::fs::write(&source, &data).unwrap();
    let mut q = json!({"document_id":"part-map","path":file,"variant":"Standard","snapshot":{"path":source,"sha256":file_digest(&data)}});
    let first = c.ok("design_compare", q.clone());
    assert_eq!(first["mode"], "snapshot");
    assert_eq!(first["conflicts"], json!(["Depth"]));
    assert_eq!(first["can_sync"], false);
    assert_eq!(first["details"][3]["decision"], "both_agree");
    assert_eq!(first["model_updates"], json!(["Height"]));
    assert_eq!(first["workbook_updates"], json!(["寬度"]));
    let apply = |c: &mut Client, q: &Value, v: &Value| {
        c.call(
            "design_sync",
            json!({"review":q,"fingerprint":v["fingerprint"]}),
        )
    };
    assert_eq!(apply(&mut c, &q, &first)["result"]["isError"], true);
    q["baseline_sha256"] = first["baseline_sha256"].clone();
    q["resolutions"] = json!([{"name":"Depth","keep":"workbook"}]);
    let choose_book = c.ok("design_compare", q.clone());
    assert_eq!(choose_book["model_updates"], json!(["Height", "Depth"]));
    q["resolutions"][0]["keep"] = json!("model");
    assert_eq!(apply(&mut c, &q, &choose_book)["result"]["isError"], true);
    let choice = c.ok("design_compare", q.clone());
    assert_eq!(choice["can_sync"], true);
    assert_eq!(choice["workbook_updates"], json!(["寬度", "Depth"]));
    let sync = json!({"review":q,"fingerprint":choice["fingerprint"]});
    let mut automatic = sync.clone();
    automatic["watch"] = json!({"interval_seconds":2,"duration_seconds":30});
    assert_eq!(c.call("design_sync", automatic)["result"]["isError"], true);
    let saved = c.ok("design_sync", sync.clone());
    assert_eq!(saved["model_written"], false);
    assert_eq!(saved["backup"]["sha256"], file_digest(&data));
    assert_eq!(original, std::fs::read(&file).unwrap());
    assert_eq!(data, std::fs::read(&source).unwrap());
    let output = &saved["output"];
    let path = output["path"].as_str().unwrap();
    let mut book: Xlsx<_> = open_workbook(path).unwrap();
    let grid = book.worksheet_range("Parameters").unwrap();
    for (i, val) in ["35 mm", "15 mm", "45 mm", "6 mm", "2"].iter().enumerate() {
        assert_eq!(grid[(i + 1, 1)].to_string(), *val);
        assert_eq!(grid[(i + 1, 3)].to_string(), *val);
        assert_eq!(grid[(i + 1, 4)].to_string(), rows[i][4]);
    }
    assert_eq!(
        c.ok("design_preview", json!({"path":path,"variant":"Standard"}))["changes"],
        json!([])
    );
    let req = json!({"path":path,"variant":"Standard","snapshot":output["snapshot"],"document_id":"part-map","baseline_sha256":output["baseline_sha256"]});
    let clean = c.ok("design_compare", req);
    assert_eq!(clean["changed"], false, "{clean}");
    assert_eq!(clean["details"], json!([]));
    let mut changed = rows;
    changed[1][3] = "20 mm";
    design_file(&file, &changed);
    assert_eq!(c.call("design_sync", sync)["result"]["isError"], true);
    changed[1][1] = "1 mm";
    design_file(&file, &changed);
    assert_eq!(
        c.call("design_compare", q.clone())["result"]["isError"],
        true
    );
    std::fs::write(&file, &original).unwrap();
    std::fs::write(&source, b"changed").unwrap();
    assert_eq!(c.call("design_compare", q)["result"]["isError"], true);
    assert_eq!(c.ok("design_watch_status", json!({}))["running"], false);
    assert_eq!(
        c.call("stop_design_watch", json!({"watch_id":"no worker"}))["result"]["isError"],
        true
    );
}
#[test]
fn design_merge_guards() {
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("Input.xlsx");
    let source = dir.path().join("Saved.json");
    let data = serde_json::to_vec(&json!({"document_id":"plate","parameters":[
        {"name":"OffsetA","units":"mm","expression":"OffsetB * 2"},
        {"name":"OffsetB","units":"mm","expression":"10 mm"}
    ]}))
    .unwrap();
    std::fs::write(&source, &data).unwrap();
    let mut c = Client::with_keys(Some(dir.path()));
    let q = json!({"document_id":"plate","path":file,"variant":"Standard","snapshot":{"path":source,"sha256":file_digest(&data)}});
    let rows = [
        ["OffsetA", "5 mm", "mm", "5 mm", ""],
        ["OffsetB", "10 mm", "mm", "OffsetA + 2 mm", ""],
    ];
    design_file(&file, &rows);
    let cycle = c.ok("design_compare", q.clone());
    assert_eq!(cycle["analysis"]["acyclic"], false);
    assert_eq!(cycle["can_sync"], false);
    let mut wrong = q.clone();
    wrong["document_id"] = json!("other");
    assert_eq!(c.call("design_compare", wrong)["result"]["isError"], true);
    let mut stale = q.clone();
    stale["resolutions"] = json!([{"name":"OffsetA","keep":"model"}]);
    assert_eq!(c.call("design_compare", stale)["result"]["isError"], true);
    for (col, value) in [(0, "OffsetB"), (2, "in"), (3, "=1+2")] {
        let mut bad = rows;
        bad[0][col] = value;
        design_file(&file, &bad);
        assert_eq!(
            c.call("design_compare", q.clone())["result"]["isError"],
            true
        );
    }
}
#[test]
fn visual_review() {
    let dir = tempfile::tempdir().unwrap();
    let mut c = Client::with_keys(Some(dir.path()));
    let sphere = json!({"kind":"body","view":{"shape":{"seed":{"kind":"sphere","radius_mm":20,"segments":24,"rings":16}},"size":256}});
    let base = c.ok("visual_baseline", json!({"source":sphere}));
    assert_eq!(base["width"], 256);
    let data = std::fs::read(base["path"].as_str().unwrap()).unwrap();
    assert_eq!(base["sha256"], file_digest(&data));
    let png = json!({"kind":"png","path":base["path"],"sha256":base["sha256"]});
    let mut q = json!({"before":png,"after":sphere});
    let same = c.ok("visual_compare", q.clone());
    assert_eq!(same["pass"], true);
    assert_eq!(same["changed_pixels"], 0);
    assert_eq!(same["region_count"], 0);
    q["after"]["view"]["style"] = json!("zebra");
    let changed = c.ok("visual_compare", q.clone());
    assert_eq!(changed["pass"], false);
    assert!(changed["changed_pixels"].as_u64().unwrap() > 10_000);
    let saved: Value =
        serde_json::from_slice(&std::fs::read(changed["report_path"].as_str().unwrap()).unwrap())
            .unwrap();
    assert_eq!(saved, changed);
    for key in ["overlay", "before", "after"] {
        assert_eq!(
            changed[key]["sha256"],
            file_digest(&std::fs::read(changed[key]["path"].as_str().unwrap()).unwrap())
        );
    }
    q["options"] = json!({"allowed_percent":100});
    assert_eq!(c.ok("visual_compare", q.clone())["pass"], true);
    q["after"]["view"]["size"] = json!(200);
    assert_eq!(
        c.call("visual_compare", q.clone())["result"]["isError"],
        true
    );
    q["after"] = png;
    q["before"]["sha256"] = json!("wrong");
    assert_eq!(c.call("visual_compare", q)["result"]["isError"], true);
    assert_eq!(std::fs::read(base["path"].as_str().unwrap()).unwrap(), data);
}
#[test]
fn ide_bindings() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("Locator.ide");
    let bytes = b"validation only";
    std::fs::write(&path, bytes).unwrap();
    let mut c = Client::with_keys(Some(dir.path()));
    let mut req = json!({"document_id":"Existing","steps":[{"op":"insert_ifeature","input":{
        "name":"Locator","path":path,"row":1,"expected_member":"Type1","sha256":file_digest(bytes),
        "bindings":[{"kind":"plane","index":1,"support":{"kind":"plane","name":"XY"},"position":{"point_mm":[15,20,0],"x_axis":[1,0,0],"rotation_deg":30}},
          {"kind":"vector","index":2,"support":{"kind":"axis","name":"Y"},"flip":true},
          {"kind":"sketch","index":3,"sketch":"Guide","element":{"kind":"line","index":1}},
          {"kind":"dimension","index":4,"expression":"12 mm"},
          {"kind":"entity","index":5,"support":{"kind":"vertex","body":1,"index":2}}]}}]});
    assert_eq!(c.ok("validate_model", req.clone())["valid"], true);
    for (pointer, value) in [
        ("/row", json!(null)),
        ("/bindings/0/position/x_axis", json!([0, 0, 0])),
        ("/bindings/0/position/rotation_deg", json!(361)),
        ("/bindings/0/position/point_mm", json!([1, 2, 3])),
        ("/bindings/1/support/kind", json!("point")),
        ("/bindings/2/element/index", json!(0)),
        ("/bindings/4/index", json!(1)),
    ] {
        let mut bad = req.clone();
        *bad["steps"][0]["input"].pointer_mut(pointer).unwrap() = value;
        assert_eq!(
            c.call("validate_model", bad)["result"]["isError"],
            true,
            "{pointer}"
        );
    }
    std::fs::write(&path, b"changed").unwrap();
    assert_eq!(
        c.call("validate_model", req.clone())["result"]["isError"],
        true
    );
    req["steps"][0]["input"]["sha256"] = Value::Null;
    assert_eq!(c.ok("validate_model", req)["valid"], true);
}

#[test]
fn ipart_preflight() {
    let dir = tempfile::tempdir().unwrap();
    let mut c = Client::with_keys(Some(dir.path()));
    let factory = dir.path().join("Sample.ipt");
    let cache = dir.path().join("Sample");
    let s = json!({"factory_file":factory,"sha256":"a".repeat(64),"index":2,"member":"規格 1.5","part_name":"規格 1.5.ipt",
      "custom_factory":false,"cache_dir":cache,"cells":[{"heading":"Part","value":"M6","custom":false,"valid":true}]});
    let mut q = json!({"snapshot":s,"request_id":"member-t1"});
    let preview = c.ok("ipart_plan", q.clone());
    assert_eq!(preview["available"], true);
    let dest = cache.join("規格 1.5.ipt");
    assert_eq!(preview["path"], json!(dest));
    assert!(!cache.exists());
    std::fs::create_dir(&cache).unwrap();
    std::fs::write(&dest, b"do not replace").unwrap();
    assert_eq!(c.ok("ipart_plan", q.clone())["available"], false);
    for name in [
        r"..\escape",
        r"\\x\p",
        r"C:\other\foreign.ipt",
        "LPT1.ipt",
        "x:extra",
        "wire. ",
        "CON.ipt",
        "NUL.txt",
        "..",
        "",
    ] {
        let mut bad = q.clone();
        bad["snapshot"]["part_name"] = json!(name);
        assert_eq!(
            c.call("ipart_plan", bad)["result"]["isError"],
            true,
            "{name}"
        );
    }
    assert_eq!(std::fs::read(dest).unwrap(), b"do not replace");
    q["snapshot"]["custom_factory"] = json!(true);
    q["snapshot"]["cache_dir"] = Value::Null;
    q["name"] = json!("螺栓 17");
    let custom = |n: &str| json!({"heading":n,"value":"5 mm","custom":true,"valid":true});
    for heading in ["A", "B", "C"] {
        q["snapshot"]["cells"]
            .as_array_mut()
            .unwrap()
            .push(custom(heading));
    }
    let defaults = c.ok("ipart_plan", q.clone());
    assert_eq!(defaults["native_defaults"], true);
    q["overrides"] = json!([{"column":4,"value":"9 mm"},{"column":2,"value":"7 mm"}]);
    let custom = c.ok("ipart_plan", q.clone());
    assert_eq!(
        custom["ordered_custom_values"],
        json!(["7 mm", "5 mm", "9 mm"])
    );
    assert_ne!(custom["fingerprint"], defaults["fingerprint"]);
    assert_eq!(custom, c.ok("ipart_plan", q.clone()));
    let path = std::path::Path::new(custom["path"].as_str().unwrap());
    assert!(path.starts_with(dir.path().join("ipart")) && path.ends_with("螺栓 17.ipt"));
    assert!(!path.parent().unwrap().exists());
    for (pointer, value) in [
        ("/overrides/0/column", json!(1)),
        ("/overrides/0/column", json!(2)),
        ("/overrides/0/column", json!(0)),
        ("/overrides/0/value", json!("=1+1")),
        ("/name", json!("../item")),
        ("/name", json!("item.ipt")),
        ("/request_id", json!("long/name1")),
        ("/snapshot/cells/0/valid", json!(false)),
    ] {
        let mut bad = q.clone();
        *bad.pointer_mut(pointer).unwrap() = value;
        assert_eq!(
            c.call("ipart_plan", bad)["result"]["isError"],
            true,
            "{pointer}"
        );
    }
    assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 1);
}
#[test]
#[ignore = "Uses the Inventor 2023 Web sample IPTs with Apprentice"]
fn saved_ipart_identity() {
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    let mut c = Client::new();
    for name in ["my_part1.ipt", "bevel_gear-1.ipt", "scissor_spring-1.ipt"] {
        let path = std::path::Path::new(&root).join(name);
        let before = std::fs::read(&path).unwrap();
        let src = json!({"path":path});
        let ordinary = c.ok("ipart_inspect", json!({"source":src}));
        assert_eq!(ordinary["kind"], "ordinary_part");
        assert!(ordinary["geometry_version"].is_string());
        assert_eq!(
            c.call("ipart_inspect", json!({"source":src,"row":1}))["result"]["isError"],
            true
        );
        assert_eq!(before, std::fs::read(&path).unwrap());
    }
}
#[test]
#[ignore = "Uses Inventor 2023 Apprentice to verify NURBS geometry"]
fn nurbs_geometry() {
    let mut c = Client::new();
    let recipe: Value =
        serde_json::from_str(include_str!("../examples/periodic_paths.json")).unwrap();
    let mut planar = recipe["steps"][0]["input"]["entities"][0].clone();
    let mut spatial = recipe["steps"][1]["input"]["curve"].clone();
    for (key, spec) in [("planar", &mut planar), ("spatial", &mut spatial)] {
        spec.as_object_mut().unwrap().remove("kind");
        for by_length in [false, true] {
            let v = c.ok("nurbs_plan", json!({(key):spec,"by_length":by_length}));
            assert_eq!(v["periodic_input"], true);
            assert_eq!(v["native_closed"], true);
            assert!(v["max_sample_error_mm"].as_f64().unwrap() < 1e-6);
            assert!(v["seam_gap_mm"].as_f64().unwrap() < 1e-6);
            let pts = v["samples"].as_array().unwrap();
            assert_eq!(pts.len(), 5);
            if by_length {
                let half = v["length_mm"].as_f64().unwrap() / 2.;
                assert!((pts[2]["distance_mm"].as_f64().unwrap() - half).abs() < 1e-4);
            }
        }
    }
    let loop2 = json!({"order":3,"periodic":true,"poles_mm":[[0,0],[20,0],[20,20],[0,20]]});
    let plan = c.ok("nurbs_plan", json!({"planar":loop2}));
    assert!((plan["length_mm"].as_f64().unwrap() - 64.92900961).abs() < 1e-5);
    let mut input = loop2;
    input["kind"] = json!("nurbs");
    let cuts = c.ok("curve_plan", json!({"curve":input,"cuts":[0.25,0.5,0.75]}));
    for segment in cuts["segments"].as_array().unwrap() {
        assert!((segment["length_mm"].as_f64().unwrap() - 16.2322524).abs() < 1e-5);
    }
    let circle = json!({"order":3,"poles_mm":[[10,0,3],[10,10,3],[0,10,3]],"weights":[1.,std::f64::consts::FRAC_1_SQRT_2,1.],"knots":[0,0,0,1,1,1]});
    let quarter = c.ok("nurbs_plan", json!({"spatial":circle}));
    assert!((quarter["length_mm"].as_f64().unwrap() - 5. * std::f64::consts::PI).abs() < 1e-5);
    assert_eq!(quarter["native_closed"], false);
    let scaled = json!({"order":2,"periodic":true,"poles_mm":[[10,5,2],[30,5,2],[30,25,2],[10,25,2]],"weights":[2,3,4,5]});
    let t = c.ok(
        "nurbs_plan",
        json!({"spatial":scaled,"fractions":[0,0.125,1]}),
    );
    for (row, expected) in
        t["samples"]
            .as_array()
            .unwrap()
            .iter()
            .zip([[10., 5., 2.], [22., 5., 2.], [10., 5., 2.]])
    {
        for (v, goal) in row["point_mm"].as_array().unwrap().iter().zip(expected) {
            assert!((v.as_f64().unwrap() - goal).abs() < 1e-7);
        }
    }
}
fn nurbs_edit_job() -> Value {
    serde_json::from_str(include_str!("../examples/nurbs_edits.json")).unwrap()
}
#[test]
fn checked_nurbs_recipe() {
    let mut c = Client::new();
    let job = nurbs_edit_job();
    assert_eq!(c.ok("validate_model", job.clone())["valid"], true);
    let edit = &job["steps"][4];
    let reject_external = |c: &mut Client, step: &Value, reason: &str| {
        let out = c.call(
            "validate_model",
            json!({"document_id":"existing","steps":[step]}),
        );
        assert_eq!(out["result"]["isError"], true);
        assert!(
            out["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains(reason),
            "{out}"
        );
    };
    reject_external(&mut c, edit, "supply its fingerprint");
    let mut invalid = edit.clone();
    invalid["input"]["fingerprint"] = json!("abc");
    reject_external(&mut c, &invalid, "Invalid fixed spline fingerprint");
    let mut wrong = job["steps"].clone();
    wrong[2]["input"]["index"] = json!(2);
    rejected(&mut c, wrong, "No fixed spline");
    let mut repeated = job["steps"].clone();
    repeated.as_array_mut().unwrap().push(edit.clone());
    rejected(&mut c, repeated, "Source differs");
    for (edits, error) in [
        (json!([]), "1-64"),
        (
            json!([{"kind":"set_weight","index":0,"weight":1}]),
            "Index 0",
        ),
        (
            json!([{"kind":"set_weight","index":5,"weight":0}]),
            "positive weight",
        ),
        (
            json!([{"kind":"set_pole","index":2,"point_mm":[0,0]}]),
            "Expected 3 coordinates",
        ),
        (
            json!([{"kind":"set_knot","index":4,"value":2.5}]),
            "nondecreasing",
        ),
        (
            json!([{"kind":"set_knot","index":3,"value":0.1}]),
            "interior knots",
        ),
        (json!([{"kind":"insert_knot","value":0}]), "strictly inside"),
        (
            json!([{"kind":"insert_knot","value":1},{"kind":"insert_knot","value":1}]),
            "multiplicity",
        ),
        (
            json!([{"kind":"set_pole","index":1,"point_mm":[0,0,1]}]),
            "move_endpoints",
        ),
        (
            json!([{"kind":"set_pole","index":5,"point_mm":[0,0,2]}]),
            "topology",
        ),
        (
            json!([{"kind":"set_weight","index":1,"weight":2},{"kind":"set_weight","index":1,"weight":1}]),
            "Unchanged",
        ),
    ] {
        let mut bad = job["steps"].clone();
        bad[4]["input"]["change"]["edits"] = edits;
        rejected(&mut c, bad, error);
    }
    let mut allowed = job;
    allowed["steps"][4]["input"]["change"]["edits"] =
        json!([{"kind":"set_pole","index":1,"point_mm":[0,0,1]}]);
    allowed["steps"][4]["input"]["move_endpoints"] = json!(true);
    assert_eq!(c.ok("validate_model", allowed)["valid"], true);
}

#[test]
#[ignore = "Uses Inventor 2023 Apprentice to verify edited fixed splines"]
fn nurbs_refinement() {
    let mut c = Client::new();
    let mut job = nurbs_edit_job();
    let arch = c.ok("refine_nurbs", job["steps"][2]["input"]["change"].clone());
    let poles = &arch["result"]["planar"]["poles_mm"];
    assert_eq!(poles.as_array().unwrap().len(), 6);
    assert_eq!(poles[2], json!([30., 15.]));
    assert_eq!(arch["change"]["max_sample_displacement_mm"], 5.);
    let mut change = job["steps"][4]["input"]["change"].clone();
    for i in 1..=8 {
        let r = c.ok("refine_nurbs", change);
        assert_eq!(r["insertion_only"], i > 1);
        change =
            json!({"source":r["result"],"edits":[{"kind":"insert_knot","value":0.04*i as f64}]});
        job["steps"].as_array_mut().unwrap().push(
            json!({"op":"edit_nurbs","input":{"sketch":"GuideNurbs","index":1,"change":change}}),
        );
        assert_eq!(c.ok("validate_model", job.clone())["valid"], true);
    }
    let recipe: Value =
        serde_json::from_str(include_str!("../examples/periodic_paths.json")).unwrap();
    for (key, mut curve, u) in [
        (
            "planar",
            recipe["steps"][0]["input"]["entities"][0].clone(),
            5.9,
        ),
        ("spatial", recipe["steps"][1]["input"]["curve"].clone(), 7.8),
    ] {
        curve.as_object_mut().unwrap().remove("kind");
        let r=c.ok("refine_nurbs",json!({"source":{(key):curve},"edits":[{"kind":"insert_knot","value":0.25},{"kind":"insert_knot","value":u}]}));
        assert_eq!(r["result"][key]["periodic"], true);
        assert!(r["change"]["max_sample_displacement_mm"].as_f64().unwrap() < 1e-9);
        assert!(r["length_delta_mm"].as_f64().unwrap().abs() < 1e-6);
        let native = c.ok("nurbs_plan", r["after"]["native_definition"].clone());
        assert_eq!(native["native_closed"], true);
        assert!(
            (native["length_mm"].as_f64().unwrap() - r["before"]["length_mm"].as_f64().unwrap())
                .abs()
                < 1e-6
        );
    }
}
fn scenario_nurbs_edits(c: &mut Client) {
    let built = c.ok("build_model", nurbs_edit_job());
    let doc = &built["document"]["document_id"];
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":doc}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    assert!((volume(c) - 2400.).abs() < 0.1);
    for (sketch, spatial) in [("GuideNurbs", true), ("NurbsSection", false)] {
        let query = json!({"document_id":doc,"sketch":sketch,"spatial":spatial,"index":1});
        let state = c.ok("inspect_nurbs", query.clone());
        assert_eq!(state["can_edit"], true, "{state}");
        assert_eq!(state["pole_count"], 6);
        let edits = if spatial {
            let k = &state["source"]["spatial"]["knots"];
            let u = (k[2].as_f64().unwrap() + k[3].as_f64().unwrap()) / 2.;
            json!([{"kind":"insert_knot","value":u}])
        } else {
            json!([{"kind":"set_pole","index":2,"point_mm":[10,10]},{"kind":"set_pole","index":3,"point_mm":[30,10]}])
        };
        let change = json!({"source":state["source"],"edits":edits});
        let preview = c.ok("refine_nurbs", change.clone());
        let request = json!({"document_id":doc,"input":{"sketch":sketch,"index":1,"fingerprint":state["fingerprint"],"change":change}});
        c.ok("edit_nurbs", request.clone());
        let after = c.ok("inspect_nurbs", query.clone());
        assert_eq!(state["reference_hash"], after["reference_hash"]);
        assert_ne!(state["fingerprint"], after["fingerprint"]);
        assert!(
            (after["length_mm"].as_f64().unwrap()
                - preview["after"]["length_mm"].as_f64().unwrap())
            .abs()
                < 1e-5
        );
        let stale = c.call("edit_nurbs", request);
        assert!(
            stale["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains("Stale NURBS fingerprint"),
            "{stale}"
        );
        assert_eq!(c.ok("inspect_nurbs", query)["source"], after["source"]);
        assert!((volume(c) - if spatial { 2400. } else { 1600. }).abs() < 0.1);
    }
}
#[test]
fn nurbs_guards() {
    let mut c = Client::new();
    let recipe: Value =
        serde_json::from_str(include_str!("../examples/periodic_paths.json")).unwrap();
    for (key, value) in [
        ("knots", json!([0, 0, 2, 3, 4, 5, 6])),
        ("knots", json!([0, 1, 1, 1, 1, 5, 6])),
        ("knots", json!([0, 1, 2, 3, 4, 5])),
        ("order", json!(7)),
        ("weights", json!([1, 2, 3, 4, 5, 0])),
        (
            "poles_mm",
            json!([
                [1, 0, 0],
                [2, 0, 1],
                [4, 1, 0],
                [2, 2, 2],
                [2, 3, 4],
                [1, 0, 0]
            ]),
        ),
    ] {
        let mut bad = recipe.clone();
        bad["steps"][1]["input"]["curve"][key] = value;
        assert_eq!(c.call("validate_model", bad)["result"]["isError"], true);
    }
    for fractions in [json!([]), json!([-0.1]), json!([0.4, 0.4]), json!([1.2])] {
        let bad=c.call("nurbs_plan",json!({"planar":{"order":2,"poles_mm":[[0,0],[1,2]],"knots":[0,0,1,1]},"fractions":fractions}));
        assert_eq!(bad["result"]["isError"], true);
    }
}

fn scenario_open_ellipse_trim(c: &mut Client) {
    // No source dimensions. The retained arcs must share two new reference
    // parameters, not four independent literal dimensions.
    let step = json!({"op":"constrained_sketch","input":{"name":"OpenArch","plane":"XY","network":{
        "points_mm":[[0,0],[20,0],[-20,0],[10,0],[10,16],[-10,0],[-10,16]],
        "lines":[[4,5],[6,7]],"construction_lines":[1,2],
        "ellipses":[{"center":1,"major_radius_mm":20,"minor_radius_mm":10,"arc":{"start":2,"end":3,"counterclockwise":true}}]
    }}});
    let part = c.ok("build_model", json!({"steps":[step]}));
    let id = &part["document"]["document_id"];
    let info = |c: &mut Client, kind: &str| {
        c.ok(
            "sketch_info",
            json!({"document_id":id,"sketch":"OpenArch","kind":kind}),
        )
    };
    let source = info(c, "elliptical_arc");
    let lines = info(c, "line");
    let expected = json!({"curve":source["items"][0]["trim_geometry"],"boundaries":[lines["items"][0]["trim_geometry"],lines["items"][1]["trim_geometry"]],"pick_mm":[0,10]});
    let plan = c.ok("trim_plan", expected.clone());
    let edit = json!({"entity":{"kind":"elliptical_arc","index":1},"boundaries":[{"kind":"line","index":1},{"kind":"line","index":2}],"expected":expected});
    let probe=c.ok("probe_trim",json!({"document_id":id,"geometry_version":source["geometry_version"],"sketch":"OpenArch","edit":edit}));
    assert_eq!(probe["fits"], true, "{probe}");
    assert_eq!(probe["rollback_verified"], true);
    let after = info(c, "elliptical_arc");
    assert_eq!(after["total"], 1);
    assert_eq!(after["dimensions"], 0);
    let trim = &probe["trial"]["trim"];
    let dims = trim["ellipse_dimensions"].as_array().unwrap();
    assert_eq!(dims.len(), 6);
    for (i, d) in dims.iter().enumerate() {
        assert_eq!(d["created"], true);
        assert_eq!(d["reference"], i < 2);
        if i >= 2 {
            assert_eq!(d["source_parameter"], dims[i % 2]["name"]);
        }
    }
    assert_eq!(trim["retained"].as_array().unwrap().len(), 2);
    assert_eq!(trim["retained_length_mm"], plan["retained_length_mm"]);
    let mut applied = edit.clone();
    applied["action"] = json!("trim_span");
    c.ok(
        "build_model",
        json!({"document_id":id,"geometry_version":source["geometry_version"],"steps":[
        {"op":"modify_sketch","input":{"sketch":"OpenArch","edit":applied}}]}),
    );
    let q = json!({"document_id":id,"sketch":"OpenArch"});
    let inspected = c.ok("inspect_freedom", q.clone());
    let a = &inspected["analysis"];
    assert_eq!(a["degrees_of_freedom"], 15, "{inspected}");
    assert_eq!(a["shared_ellipse_incidence"].as_array().unwrap().len(), 2);
    assert_eq!(a["dependent_constraints"], json!([]));
    let origins = inspected["constraint_sources"].as_array().unwrap();
    assert_eq!(
        origins
            .iter()
            .filter(|o| o["radius_source"]["reference"] == true)
            .count(),
        4
    );
    assert_eq!(inspected["can_complete"], true, "{inspected}");
    assert_eq!(
        a["suggestions"][0],
        json!({"kind":"ground_ellipse","ellipse":1})
    );
    c.ok(
        "complete_freedom",
        json!({"document_id":id,"sketch":"OpenArch","fingerprint":inspected["fingerprint"]}),
    );
    let final_state = c.ok("inspect_freedom", q);
    assert_eq!(
        final_state["native_constraint_status"], 51713,
        "{final_state}"
    );
    for dim in &dims[..2] {
        assert_eq!(
            final_state["constraint_sources"]
                .as_array()
                .unwrap()
                .iter()
                .filter(|c| c["radius_source"]["reference"] == true
                    && c["radius_source"]["parameter"] == dim["name"])
                .count(),
            2,
            "{final_state}"
        );
    }
    assert_eq!(final_state["analysis"]["dependent_constraints"], json!([]));
    assert_eq!(
        final_state["analysis"]["degrees_of_freedom"], 0,
        "{final_state}"
    );
    assert_eq!(
        final_state["analysis"]["ellipse_trim_links"],
        a["ellipse_trim_links"]
    );
}
fn linked_recipe() -> Value {
    serde_json::from_str(include_str!("../examples/linked_ellipse.json")).unwrap()
}
#[test]
fn linked_open_arch_support_and_ends() {
    let mut c = Client::new();
    let mut net = json!({
        "points_mm":[[0,0],[20,0],[-20,0],[12,8],[-12,8]],
        "ellipses":[
          {"center":1,"major_radius_mm":20,"minor_radius_mm":10,"construction":true,"arc":{"start":2,"end":3}},
          {"center":1,"major_radius_mm":20,"minor_radius_mm":10,"arc":{"start":2,"end":4}},
          {"center":1,"major_radius_mm":20,"minor_radius_mm":10,"arc":{"start":5,"end":3}}
        ],
        "constraints":linked_recipe()["steps"][0]["input"]["network"]["constraints"]
            .as_array().unwrap()[4..10].to_vec()
    });
    let a = c.ok("sketch_dof", net.clone());
    assert_eq!(a["degrees_of_freedom"], 9, "{a}");
    assert_eq!(a["shared_ellipse_incidence"].as_array().unwrap().len(), 2);
    assert_eq!(
        a["suggestions"][0],
        json!({"kind":"ground_ellipse","ellipse":1})
    );
    let mut locked = net.clone();
    locked["constraints"]
        .as_array_mut()
        .unwrap()
        .extend(a["suggestions"].as_array().unwrap().clone());
    let solved = c.ok("sketch_dof", locked);
    assert_eq!(solved["degrees_of_freedom"], 0);
    assert_eq!(solved["dependent_constraints"], json!([]));
    // A driving radius already fixes part of the support. A whole-support
    // ground would overconstrain the original dimension.
    net["constraints"]
        .as_array_mut()
        .unwrap()
        .push(json!({"kind":"ellipse_radius","ellipse":1,"major":true}));
    let partial = c.ok("sketch_dof", net);
    assert_eq!(partial["degrees_of_freedom"], 8);
    assert!(
        !partial["suggestions"]
            .as_array()
            .unwrap()
            .iter()
            .any(|s| s["kind"] == "ground_ellipse")
    );
}

#[test]
fn linked_ellipse_freedom() {
    let mut c = Client::new();
    let mut net = linked_recipe()["steps"][0]["input"]["network"].clone();
    let full = c.ok("sketch_dof", net.clone());
    assert_eq!(full["variables"], 19);
    assert_eq!(full["rank"], 19, "{full}");
    assert_eq!(full["dependent_constraints"], json!([]));
    assert_eq!(full["ellipse_trim_links"].as_array().unwrap().len(), 2);
    for i in [4, 5, 6, 7, 8, 9] {
        let mut bad = net.clone();
        bad["constraints"].as_array_mut().unwrap().remove(i);
        assert_eq!(c.call("sketch_dof", bad)["result"]["isError"], true);
    }
    for i in 0..6 {
        let mut bad = net.clone();
        match i {
            0 => bad["ellipses"][0]["construction"] = json!(false),
            1 => bad["ellipses"][2]["arc"]["counterclockwise"] = json!(true),
            2 => bad["constraints"][5]["source"] = json!(0),
            3 => bad["constraints"][5]["ellipse"] = json!(2_000_000),
            4 => bad["constraints"][5]["major"] = json!(false),
            _ => bad["constraints"][7]["major"] = json!([false, false]),
        }
        assert_eq!(
            c.call("sketch_dof", bad)["result"]["isError"],
            true,
            "case {i}"
        );
    }
    net["constraints"].as_array_mut().unwrap().drain(2..4);
    let mut conflict = net.clone();
    conflict["constraints"]
        .as_array_mut()
        .unwrap()
        .push(json!({"kind":"ellipse_radius","ellipse":2,"major":false}));
    assert_eq!(c.call("sketch_dof", conflict)["result"]["isError"], true);
    let free = c.ok("sketch_dof", net.clone());
    assert_eq!(free["degrees_of_freedom"], 2, "{free}");
    assert_eq!(
        free["suggestions"],
        json!([{"kind":"ellipse_radius","ellipse":1,"major":true},{"kind":"ellipse_radius","ellipse":1,"major":false}])
    );
    assert_eq!(
        free["mobile"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|e| e["major_radius"] == true && e["minor_radius"] == true)
            .count(),
        3
    );
    net["constraints"]
        .as_array_mut()
        .unwrap()
        .extend(free["suggestions"].as_array().unwrap().iter().cloned());
    assert_eq!(c.ok("sketch_dof", net)["degrees_of_freedom"], 0);
}
fn scenario_linked_ellipse(c: &mut Client) {
    let part = c.ok("build_model", linked_recipe());
    let id = &part["document"]["document_id"];
    let dims = &part["result"]["steps"][0]["dimensions"];
    for j in 2..6 {
        assert_eq!(dims[j]["source_parameter"], dims[j % 2]["name"]);
        assert_eq!(dims[j]["source_reference"], false);
    }
    for (a, b, w, change) in [
        (20., 10., 12., None),
        (24., 10., 12., Some((0, 24.))),
        (24., 12., 12., Some((1, 12.))),
        (24., 12., 15., Some((6, 15.))),
    ] {
        if let Some((i, d)) = change {
            c.ok("set_length",json!({"document_id":id,"name":dims[i]["name"],"expected_expression":dims[i]["expression"],"value_mm":d}));
        }
        let rep = c.ok(
            "inspect_freedom",
            json!({"document_id":id,"sketch":"OvalBand"}),
        );
        let analysis = &rep["analysis"];
        assert_eq!(analysis["degrees_of_freedom"], 0, "{rep}");
        assert_eq!(analysis["ellipse_trim_links"].as_array().unwrap().len(), 2);
        assert_eq!(analysis["dependent_constraints"], json!([]));
        let t: f64 = w / a;
        let volume = 12. * a * b * (t.asin() + t * (1. - t * t).sqrt());
        let mass = c.ok("mass_properties", json!({"document_id":id}));
        assert!(
            (mass["volume_mm3"].as_f64().unwrap() - volume).abs() < 0.05,
            "{mass} vs {volume}"
        );
    }
}
fn oval_trim_recipe() -> Value {
    serde_json::from_str(include_str!("../examples/ellipse_trim.json")).unwrap()
}
#[test]
fn trim_ellipses_and_arc_boundaries() {
    let mut c = Client::new();
    let recipe = oval_trim_recipe();
    let edit = &recipe["steps"][1]["input"]["edit"];
    let mut arg = edit["expected"].clone();
    let r = c.ok("trim_plan", arg.clone());
    let near = |v: &Value, x: f64| assert!((v.as_f64().unwrap() - x).abs() < 1e-7, "{v} vs {x}");
    near(&r["removed_length_mm"], 48.44224110273838);
    assert_eq!(
        r["retained"][0]["shared_boundary_end"],
        json!(["EndSketchPoint", "StartSketchPoint"])
    );
    let oval = arg["curve"].clone();
    let mut rotated = oval.clone();
    rotated["rotation_deg"] = json!(90.);
    arg["boundaries"] = json!([rotated]);
    let out = c.ok("trim_plan", arg.clone());
    assert_eq!(out["crossings"].as_array().unwrap().len(), 4);
    let mut line = json!({"curve":{"kind":"line","start":[0,-20],"end":[0,20]},"pick_mm":[0,0],"boundaries":[r["retained"][0]["curve"]]});
    let out = c.ok("trim_plan", line.clone());
    assert_eq!(out["crossings"].as_array().unwrap().len(), 1);
    near(&out["removed_length_mm"], 30.);
    line["boundaries"][0]["arc"]["ccw"] = json!(false);
    let out = c.ok("trim_plan", line);
    near(&out["removed"]["start"][1], -10.);
    let mut q = json!({"curve":{"kind":"arc","center":[0,0],"start":[15,0],"end":[14.4,-4.2],"ccw":true},"target":{"kind":"intersection","boundary":oval,"choice":4},"mode":"trim","end":"start"});
    let out = c.ok("endpoint_plan", q.clone());
    assert_eq!(out["candidates"].as_array().unwrap().len(), 4);
    assert_eq!(out["choice"], 4);
    q["target"]["choice"] = json!(5);
    assert_eq!(c.call("endpoint_plan", q)["result"]["isError"], true);
    for radius in [20., 21., 0.] {
        arg["curve"]["minor_radius_mm"] = json!(radius);
        assert_eq!(c.call("trim_plan", arg.clone())["result"]["isError"], true);
    }
}
fn scenario_trim_ellipse(c: &mut Client) {
    let recipe = oval_trim_recipe();
    let steps = recipe["steps"].as_array().unwrap();
    let fresh = c.ok("build_model", json!({"steps":[steps[0]]}));
    let id = &fresh["document"]["document_id"];
    let dims = &fresh["result"]["steps"][0]["dimensions"];
    let inspect = |c: &mut Client, k: &str| {
        c.ok(
            "sketch_info",
            json!({"document_id":id,"sketch":"HalfOval","kind":k}),
        )
    };
    let info = inspect(c, "ellipse");
    let version = &info["geometry_version"];
    let mut edit = steps[1]["input"]["edit"].clone();
    edit.as_object_mut().unwrap().remove("action");
    edit["expected"]["curve"] = info["items"][0]["trim_geometry"].clone();
    let mut probe =
        json!({"document_id":id,"geometry_version":version,"sketch":"HalfOval","edit":edit});
    let trial = c.ok("probe_trim", probe.clone());
    assert_eq!(trial["fits"], true, "{trial}");
    assert_eq!(trial["rollback_verified"], true);
    assert_eq!(inspect(c, "elliptical_arc")["total"], 0);
    probe["edit"]["expected"]["curve"]["major_radius_mm"] = json!(19.);
    let stale = c.ok("probe_trim", probe);
    assert_eq!(stale["fits"], false);
    assert_eq!(stale["rollback_verified"], true);
    let done = c.ok(
        "build_model",
        json!({"document_id":id,"geometry_version":version,"steps":&steps[1..]}),
    );
    let trim = &done["result"]["steps"][0]["trim"];
    assert_eq!(trim["dimensions_preserved"], 2);
    assert_eq!(trim["relations_added"], json!(["AddParallel"]));
    for i in 0..2 {
        let link = &trim["ellipse_dimensions"][i + 2];
        assert_eq!(link["source_parameter"], dims[i]["name"]);
        assert_eq!(link["reference"], false);
    }
    for (major, minor, change) in [
        (20., 10., None),
        (24., 10., Some((0, 24.))),
        (24., 12., Some((1, 12.))),
    ] {
        if let Some((i, value)) = change {
            c.ok("set_length",json!({"document_id":id,"name":dims[i]["name"],"expected_expression":dims[i]["expression"],"value_mm":value}));
        }
        let freedom = c.ok(
            "inspect_freedom",
            json!({"document_id":id,"sketch":"HalfOval"}),
        );
        assert_eq!(freedom["analysis"]["degrees_of_freedom"], 0, "{freedom}");
        assert_eq!(
            freedom["analysis"]["ellipse_trim_links"],
            json!([{"source":1,"ellipse":2,"root":1}])
        );
        let item = inspect(c, "elliptical_arc");
        assert_eq!(item["total"], 1);
        let data = &item["items"][0]["trim_geometry"];
        for (field, mm) in [("major_radius_mm", major), ("minor_radius_mm", minor)] {
            assert!((data[field].as_f64().unwrap() - mm).abs() < 1e-5);
        }
        let mass = c.ok("mass_properties", json!({"document_id":id}));
        assert!(
            (mass["volume_mm3"].as_f64().unwrap() - 3. * std::f64::consts::PI * major * minor)
                .abs()
                < 0.05
        );
    }
}
fn trim_recipe() -> Value {
    serde_json::from_str(include_str!("../examples/trim_span.json")).unwrap()
}
#[test]
fn span_plans_and_guardrails() {
    let mut c = Client::new();
    let mut recipe = trim_recipe();
    let edit = &mut recipe["steps"][4]["input"]["edit"];
    let r = c.ok("trim_plan", edit["expected"].clone());
    assert_eq!(r["original_as_construction"], true);
    let p = &r["retained"][0];
    assert_eq!(
        p["shared_boundary_end"],
        json!(["EndSketchPoint", "StartSketchPoint"])
    );
    assert_eq!(p["curve"]["ccw"], true);
    assert!((p["length_mm"].as_f64().unwrap() - 10. * std::f64::consts::PI).abs() < 1e-8);
    let mut test = edit.clone();
    test["boundaries"] = json!([]);
    let bad = |c: &mut Client, edit: &Value| {
        assert_eq!(c.call("validate_model",json!({"document_id":"test","steps":[{"op":"modify_sketch","input":{"sketch":"SemiDisk","edit":edit}}]}))["result"]["isError"],true)
    };
    bad(&mut c, &test);
    test = edit.clone();
    test["entity"]["kind"] = json!("line");
    bad(&mut c, &test);
    test = edit.clone();
    test["boundaries"][0]["kind"] = json!("arc");
    bad(&mut c, &test);
    for pick in [json!([20, 15]), json!([10, 15]), json!([20, 26])] {
        edit["expected"]["pick_mm"] = pick;
        bad(&mut c, edit);
        assert_eq!(
            c.call("trim_plan", edit["expected"].clone())["result"]["isError"],
            true
        );
    }
}
#[test]
fn span_middle_and_ends() {
    let mut c = Client::new();
    let mut q = json!({"curve":{"kind":"line","start":[0,0],"end":[40,0]},
      "boundaries":[{"kind":"circle","center":[20,0],"radius_mm":5},
        {"kind":"line","start":[10,1],"end":[10,3]},
        {"kind":"circle","center":[12,5],"radius_mm":5},
        {"kind":"line","start":[5,-1],"end":[5,3]}],"pick_mm":[20,0]});
    for (x, removed, kept) in [(20, 10, 2), (1, 5, 1), (12, 10, 2), (33, 15, 1)] {
        q["pick_mm"] = json!([x, 0]);
        let row = c.ok("trim_plan", q.clone());
        assert_eq!(row["crossings"].as_array().unwrap().len(), 3);
        assert_eq!(row["ignored_tangent_boundaries"], json!([3]));
        assert_eq!(row["removed_length_mm"], json!(removed as f64));
        assert_eq!(row["retained"].as_array().unwrap().len(), kept);
    }
    q["boundaries"][1]["start"] = json!([5, -3]);
    q["boundaries"][1]["end"] = json!([5, 1]);
    assert_eq!(c.call("trim_plan", q)["result"]["isError"], true);
}
fn scenario_open_trims(c: &mut Client) {
    let sketch = json!({"op":"sketch","input":{"name":"CutBar","plane":"XY","entities":[
        {"kind":"line","start":[0,10],"end":[50,10]},
        {"kind":"line","start":[8,10],"end":[8,25],"construction":true},
        {"kind":"line","start":[32,2],"end":[32,20],"construction":true},
        {"kind":"arc","start":[60,10],"mid":[50,20],"end":[40,10]},
        {"kind":"line","start":[45,8],"end":[45,30],"construction":true},
        {"kind":"line","start":[55,8],"end":[55,30],"construction":true}
    ]}});
    let on = json!({"op":"sketch_constraint","input":{"sketch":"CutBar","relation":"coincident","first":{"kind":"point","index":3},"second":{"kind":"line","index":1}}});
    let length = json!({"op":"sketch_constraint","input":{"sketch":"CutBar","relation":"distance","first":{"kind":"point","index":1},"second":{"kind":"point","index":2},"text_mm":[26,-4],"parameter":"BarWidth","expression":"50 mm"}});
    let radius = json!({"op":"sketch_constraint","input":{"sketch":"CutBar","relation":"radius","first":{"kind":"arc","index":1},"text_mm":[63,22],"parameter":"CutRadius","expression":"10 mm"}});
    let line = json!({"op":"modify_sketch","input":{"sketch":"CutBar","edit":{"action":"trim_span","entity":{"kind":"line","index":1},"boundaries":[{"kind":"line","index":2},{"kind":"line","index":3}],
        "expected":{"curve":{"kind":"line","start":[0,10],"end":[50,10]},"boundaries":[{"kind":"line","start":[8,10],"end":[8,25]},{"kind":"line","start":[32,2],"end":[32,20]}],"pick_mm":[20,10]}}}});
    let arc = json!({"op":"modify_sketch","input":{"sketch":"CutBar","edit":{"action":"trim_span","entity":{"kind":"arc","index":1},"boundaries":[{"kind":"line","index":4},{"kind":"line","index":5}],
        "expected":{"curve":{"kind":"arc","center":[50,10],"start":[60,10],"end":[40,10],"ccw":true},"boundaries":[{"kind":"line","start":[45,8],"end":[45,30]},{"kind":"line","start":[55,8],"end":[55,30]}],"pick_mm":[50,20]}}}});
    let part = c.ok(
        "build_model",
        json!({"steps":[sketch,on,length,radius,line,arc]}),
    );
    for (i, expected) in [(4, 26.), (5, 20. * std::f64::consts::PI / 3.)] {
        let row = &part["result"]["steps"][i]["trim"];
        assert_eq!(row["dimensions_preserved"], 2);
        assert_eq!(row["retained"].as_array().unwrap().len(), 2);
        assert_eq!(row["relations_added"].as_array().unwrap().len(), 2);
        assert_eq!(row["coincidences_reused"], usize::from(i == 4));
        assert!((row["retained_length_mm"].as_f64().unwrap() - expected).abs() < 1e-5);
    }
}
fn scenario_trim_span(c: &mut Client) {
    let recipe = trim_recipe();
    let steps = recipe["steps"].as_array().unwrap();
    let part = c.ok("build_model", json!({"steps":&steps[..4]}));
    let id = &part["document"]["document_id"];
    let version = &part["result"]["geometry_version"];
    let mut edit = steps[4]["input"]["edit"].clone();
    edit.as_object_mut().unwrap().remove("action");
    let mut probe =
        json!({"document_id":id,"geometry_version":version,"sketch":"SemiDisk","edit":edit});
    let trial = c.ok("probe_trim", probe.clone());
    assert_eq!(trial["fits"], true, "{trial}");
    assert_eq!(trial["rollback_verified"], true);
    let detail = &trial["trial"]["trim"];
    assert_eq!(detail["relations_added"], json!(["AddEqualRadius"]));
    assert_eq!(detail["dimensions_preserved"], 1);
    assert!(detail["constraints_preserved"].as_i64().unwrap() >= 2);
    probe["edit"]["expected"]["boundaries"][0]["end"] = json!([31, 15]);
    let stale = c.ok("probe_trim", probe);
    assert_eq!(stale["fits"], false);
    assert_eq!(stale["rollback_verified"], true);
    let result = c.ok(
        "build_model",
        json!({"document_id":id,"geometry_version":version,"steps":&steps[4..]}),
    );
    assert_eq!(result["committed"], true);
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":id}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    assert!((volume(c) - 400. * std::f64::consts::PI).abs() < 0.05);
    let dim = &part["result"]["steps"][3];
    c.ok("set_length",json!({"document_id":id,"name":"DiscDiameter","expected_expression":dim["expression"],"value_mm":24}));
    assert!((volume(c) - 576. * std::f64::consts::PI).abs() < 0.05);
}

#[test]
fn endpoint_choice_clipping_and_tangency() {
    let mut c = Client::new();
    let mut args = json!({"curve":{"kind":"line","start":[0,0],"end":[30,0]},"mode":"trim","end":"end",
      "target":{"kind":"intersection","boundary":{"kind":"circle","center":[15,0],"radius_mm":5}}});
    let r = c.ok("endpoint_plan", args.clone());
    assert_eq!(r["at"], json!([20., 0.]));
    assert_eq!(r["candidates"].as_array().unwrap().len(), 2);
    args["target"]["choice"] = json!(2);
    let r = c.ok("endpoint_plan", args.clone());
    assert!((r["delta_mm"].as_f64().unwrap() + 20.).abs() < 1e-8);
    args["target"]["boundary"]["center"] = json!([15, 5]);
    assert_eq!(
        c.call("endpoint_plan", args.clone())["result"]["isError"],
        true
    );
    args["target"]["choice"] = json!(1);
    let r = c.ok("endpoint_plan", args.clone());
    assert_eq!(r["candidates"].as_array().unwrap().len(), 1);
    args["target"]["boundary"] = json!({"kind":"line","start":[18,1],"end":[18,2]});
    assert_eq!(
        c.call("endpoint_plan", args.clone())["result"]["isError"],
        true
    );
    args["target"]["extend_boundary"] = json!(true);
    let r = c.ok("endpoint_plan", args.clone());
    assert_eq!(r["at"], json!([18., 0.]));
    args["target"] = json!({"kind":"intersection","boundary":{"kind":"arc","center":[15,0],"start":[15,-5],"end":[15,5],"ccw":false}});
    let r = c.ok("endpoint_plan", args);
    assert_eq!(r["candidates"].as_array().unwrap().len(), 1);
    assert!((r["at"][0].as_f64().unwrap() - 10.).abs() < 1e-8);
}
#[test]
fn endpoint_major_arc_and_split() {
    let mut c = Client::new();
    for ccw in [true, false] {
        let dir = if ccw { 1. } else { -1. };
        let mut a = json!({"curve":{"kind":"arc","center":[0,0],"start":[0,-10.*dir],"end":[-10,0],"ccw":ccw},
            "mode":"split","end":"start","target":{"kind":"distance","distance_mm":5.*std::f64::consts::PI}});
        let r = c.ok("endpoint_plan", a.clone());
        assert_eq!(r["retained"]["start"], r["added"]["end"]);
        assert!(
            (r["retained_length_mm"].as_f64().unwrap() - 10. * std::f64::consts::PI).abs() < 1e-8
        );
        assert!((r["at"][0].as_f64().unwrap() - 10.).abs() < 1e-8);
        a["mode"] = json!("extend");
        assert_eq!(
            c.call("endpoint_plan", a.clone())["result"]["isError"],
            true
        );
        a["target"]["distance_mm"] = json!(3);
        let r = c.ok("endpoint_plan", a.clone());
        assert!((r["delta_mm"].as_f64().unwrap() - 3.).abs() < 1e-8);
        a["mode"] = json!("trim");
        a["target"] = json!({"kind":"intersection","boundary":{"kind":"circle","center":[10,0],"radius_mm":10},"choice":2});
        let r = c.ok("endpoint_plan", a);
        assert!((r["at"][1].as_f64().unwrap() - dir * 75f64.sqrt()).abs() < 1e-8);
    }
}
#[test]
fn endpoint_recipe_guards() {
    let mut c = Client::new();
    let mut plan: Value =
        serde_json::from_str(include_str!("../examples/endpoint_edits.json")).unwrap();
    plan["steps"][5]["input"]["edit"]["allow_shared"] = json!(true);
    rejected(&mut c, plan["steps"].clone(), "unshared");
    plan["steps"][3]["input"]["edit"]["target"]["boundary"]["index"] = json!(1);
    rejected(&mut c, plan["steps"].clone(), "different boundary");
    plan["steps"][3]["input"]["edit"]["target"] = json!({"kind":"point","at":[10,12]});
    rejected(&mut c, plan["steps"].clone(), "off line");
    plan["steps"][3]["input"]["edit"]["target"] = json!({"kind":"distance","distance_mm":40});
    rejected(&mut c, plan["steps"].clone(), "entire curve");
}

#[test]
fn axis_plane_associative_preflight() {
    let mut c = Client::new();
    let mut recipe: Value =
        serde_json::from_str(include_str!("../examples/axis_plane.json")).unwrap();
    let validated = c.ok("validate_model", recipe.clone());
    assert_eq!(
        validated["work_dependencies"]["plane:tiltplane"],
        json!(["axis:hingeaxis", "point:aftertilt"])
    );
    let a = &validated["axis_plane_checks"];
    assert_eq!(a[0]["preview"]["normal"], json!([0., 0., 1.]));
    assert_eq!(a[1]["construction_axis"], true);
    let p = &a[1]["preview"];
    assert_eq!(p["projected_mm"], json!([8., 0., 0.]));
    assert_eq!(p["distance_to_axis_mm"], 13.);
    assert!((p["normal"][1].as_f64().unwrap() + 5. / 13.).abs() < 1e-10);
    let direct = c.ok(
        "axis_plane_plan",
        json!({"origin_mm":[5,0,0],"direction":[2,0,0],"point_mm":[8,12,5]}),
    );
    assert_eq!(p, &direct);
    recipe["steps"][2]["input"]["at_mm"] = json!([-10, 0, 0]);
    rejected(&mut c, recipe["steps"].clone(), "too close");
    recipe["steps"][6]["input"]["refs"][0] = json!({"kind":"edge","body":1,"index":1});
    let external = c.ok("validate_model", recipe.clone());
    assert!(external["axis_plane_checks"][1]["preview"].is_null());
    recipe["steps"][6]["input"]["refs"][0] = json!({"kind":"axis","name":"X"});
    rejected(&mut c, recipe["steps"].clone(), "too close");
}
#[test]
fn axis_plane_guards() {
    let mut c = Client::new();
    for (d, p) in [
        ([0, 0, 0], [0., 0., 1.]),
        ([1, 2, 3], [-3., -6., -9.]),
        ([0, 1, 0], [1e-8, 0., 0.]),
        ([1, 1, 2], [2e6, 0., 0.]),
    ] {
        let r = c.call(
            "axis_plane_plan",
            json!({"origin_mm":[0,0,0],"direction":d,"point_mm":p}),
        );
        assert_eq!(r["result"]["isError"], true, "{r}");
    }
    let mut recipe: Value =
        serde_json::from_str(include_str!("../examples/axis_plane.json")).unwrap();
    recipe["steps"].as_array_mut().unwrap().push(json!({"op":"work_geometry","input":{"kind":"derived","name":"HingeAxis","method":"normal_axis","refs":[{"kind":"point","name":"BeforeTilt"},{"kind":"plane","name":"TiltPlane"}],"redefine":true}}));
    rejected(&mut c, recipe["steps"].clone(), "Circular work geometry");
}

#[test]
#[ignore = "Requires Apprentice and Inventor 2023 Web sample files"]
fn saved_file_dependencies() {
    let mut c = Client::new();
    let paths = [
        "scissors1.iam",
        "blade_main-1.ipt",
        "blade_top-1.ipt",
        "scissor_spring-1.ipt",
    ]
    .map(|name| std::path::PathBuf::from(web_source(name)["path"].as_str().unwrap()));
    let original = paths.each_ref().map(|p| std::fs::read(p).unwrap());
    let args = json!({"paths":[paths[0],paths[1]],"focus":paths[1],"proposals":[
        {"parent":paths[1],"child":paths[2]},{"parent":paths[2],"child":paths[0]}
    ]});
    let report = c.ok("file_dependencies", args.clone());
    assert_eq!(report["node_count"], 4, "{report}");
    assert_eq!(report["reference_count"], 3);
    assert_eq!(report["cycle_count"], 0);
    assert_eq!(report["proposed_cycle_count"], 1);
    assert_eq!(report["counts"]["consumers"], 1);
    assert_eq!(report["counts"]["inputs"], 0);
    assert_eq!(report["counts"]["missing"], 0);
    assert_eq!(report["native_resolution_complete"], true);
    assert!(
        report["proposals"]
            .as_array()
            .unwrap()
            .iter()
            .all(|p| p["would_form_cycle"] == true)
    );
    let chain = report["proposals"][0]["cycle"].as_array().unwrap();
    assert_eq!(chain.len(), 4);
    assert_eq!(chain.first(), chain.last());
    assert_eq!(report["nodes"][0]["consumer"]["via"], report["focus"]);
    let mut reviewed = args.clone();
    reviewed["fingerprint"] = report["fingerprint"].clone();
    assert_eq!(c.ok("file_dependencies", reviewed.clone()), report);
    reviewed["focus"] = json!(paths[2]);
    assert_eq!(
        c.call("file_dependencies", reviewed)["result"]["isError"],
        true
    );
    let dir = tempfile::tempdir().unwrap();
    let lonely = dir.path().join("orphan.iam");
    std::fs::copy(&paths[0], &lonely).unwrap();
    let r = c.ok(
        "file_dependencies",
        json!({"paths":[lonely,paths[1],paths[2],paths[3]]}),
    );
    assert_eq!(r["counts"]["missing"], 3, "{r}");
    assert_eq!(r["native_resolution_complete"], false);
    for edge in r["references"].as_array().unwrap() {
        assert_eq!(edge["candidate_count"], 1);
        assert_eq!(edge["resolved"], false);
        let id = edge["identity_candidates"][0].as_u64().unwrap() as usize;
        assert_eq!(
            r["nodes"][id - 1]["internal_name"],
            edge["expected_internal_name"]
        );
    }
    for (p, bytes) in paths.iter().zip(original.iter()) {
        assert_eq!(&std::fs::read(p).unwrap(), bytes);
    }
    assert_eq!(std::fs::read(lonely).unwrap(), original[0]);
}
#[test]
fn dependency_request_validation() {
    let mut c = Client::new();
    for invalid in [
        json!({}),
        json!({"paths":[]}),
        json!({"paths":["relative.iam"]}),
        json!({"paths":[],"document_id":"mixed"}),
        json!({"offset":100,"document_id":"missing fingerprint"}),
    ] {
        assert_eq!(
            c.call("file_dependencies", invalid)["result"]["isError"],
            true
        );
    }
}

#[test]
#[ignore = "Requires Autodesk Apprentice and the Inventor 2023 Web assembly"]
fn pack_native_copy() {
    use std::{fs, path::Path};
    let dir = tempfile::tempdir().unwrap();
    let mut c = Client::with_keys(Some(dir.path()));
    let source = web_source("scissors1.iam");
    let p = c.ok("pack_plan", json!({"source":source}));
    assert_eq!(p["file_count"], 4);
    assert_eq!(p["reference_count"], 3);
    assert_eq!(p["repairs"], json!([]));
    let invalid = c.call("pack_copy", json!({"source":source,"fingerprint":"stale"}));
    assert_eq!(invalid["result"]["isError"], true);
    assert_eq!(fs::read_dir(dir.path()).unwrap().count(), 0);
    let copy = c.ok(
        "pack_copy",
        json!({"source":source,"fingerprint":p["fingerprint"]}),
    );
    assert_eq!(copy["verified"], true);
    let folder = Path::new(copy["directory"].as_str().unwrap());
    for member in p["files"].as_array().unwrap() {
        let bytes = fs::read(member["source"].as_str().unwrap()).unwrap();
        assert_eq!(
            bytes,
            fs::read(folder.join(member["name"].as_str().unwrap())).unwrap()
        );
    }
    let tree = c.ok("assembly_tree", json!({"source":{"path":copy["path"]}}));
    assert_eq!(tree["total"], 3);
    let bad=c.call("pack_plan",json!({"source":{"path":source["path"],"bindings":[{"parent":source["path"],"descriptor":1,"source":web_source("blade_main-1.ipt")["path"]}]}}));
    assert_eq!(bad["result"]["isError"], true);
}

#[test]
#[ignore = "Requires Autodesk Apprentice and the Inventor 2023 Web assembly"]
fn repair_orphaned_package() {
    use std::{fs, path::Path};
    let dir = tempfile::tempdir().unwrap();
    let mut c = Client::with_keys(Some(dir.path()));
    let root = dir.path().join("孤立.iam");
    let original = fs::read(web_source("scissors1.iam")["path"].as_str().unwrap()).unwrap();
    fs::write(&root, &original).unwrap();
    let inventory = c.ok("file_dependencies", json!({"paths":[root]}));
    assert_eq!(inventory["counts"]["missing"], 3);
    let mut bindings = vec![];
    for edge in inventory["references"].as_array().unwrap() {
        let name = Path::new(edge["reported_path"].as_str().unwrap())
            .file_name()
            .unwrap()
            .to_str()
            .unwrap();
        let copied = dir
            .path()
            .join(format!("candidate-{}.ipt", edge["descriptor"]));
        fs::copy(web_source(name)["path"].as_str().unwrap(), &copied).unwrap();
        bindings.push(json!({"parent":root,"descriptor":edge["descriptor"],"source":copied}));
    }
    let source = json!({"path":root,"bindings":bindings});
    let p = c.ok("pack_plan", json!({"source":source}));
    assert_eq!(p["repairs"].as_array().unwrap().len(), 3);
    for mut wrong in [source.clone(), source.clone(), source.clone()]
        .into_iter()
        .enumerate()
    {
        match wrong.0 {
            0 => {
                wrong.1["bindings"][0]["source"] = bindings[1]["source"].clone();
            }
            1 => {
                wrong.1["bindings"].as_array_mut().unwrap().pop();
            }
            _ => {
                wrong.1["bindings"]
                    .as_array_mut()
                    .unwrap()
                    .push(bindings[0].clone());
            }
        }
        assert_eq!(
            c.call("pack_plan", json!({"source":wrong.1}))["result"]["isError"],
            true
        );
    }
    let copy = c.ok(
        "pack_copy",
        json!({"source":source,"fingerprint":p["fingerprint"]}),
    );
    let reopened = c.ok("file_dependencies", json!({"paths":[copy["path"]]}));
    assert_eq!(reopened["counts"]["missing"], 0);
    assert_eq!(reopened["reference_count"], 3);
    let folder = Path::new(copy["directory"].as_str().unwrap());
    for node in reopened["nodes"].as_array().unwrap() {
        assert_eq!(
            Path::new(node["path"].as_str().unwrap()).parent(),
            Some(folder)
        );
    }
    assert_eq!(original, fs::read(&root).unwrap());
    assert_eq!(original, fs::read(copy["path"].as_str().unwrap()).unwrap());
    let unchanged = c.ok("file_dependencies", json!({"paths":[root]}));
    assert_eq!(inventory, unchanged);
}

#[test]
fn tangent_route_degrees_and_completion() {
    let mut c = Client::new();
    let recipe: Value =
        serde_json::from_str(include_str!("../examples/spatial_curves.json")).unwrap();
    let mut net = recipe["steps"][0]["input"]["network"].clone();
    let r = c.ok("spatial_dof", net.clone());
    assert_eq!(r["intrinsic_rank"], 4);
    assert_eq!(r["rank_gains"], json!([3, 1, 2, 2]));
    assert_eq!(r["degrees_of_freedom"], 3, "{r}");
    assert_eq!(r["curve_mobile"][0]["radius"], false);
    assert_eq!(r["remaining_after_suggestions"], 0, "{r}");
    net["constraints"]
        .as_array_mut()
        .unwrap()
        .extend(r["suggestions"].as_array().unwrap().clone());
    let done = c.ok("spatial_dof", net);
    assert_eq!(done["dependent_constraints"], json!([]));
    assert_eq!(done["degrees_of_freedom"], 0);
    assert!(done["curve_unit_motion"].is_null());
    let mut ring = recipe["steps"][1]["input"]["network"].clone();
    let r = c.ok("spatial_dof", ring.clone());
    assert_eq!(r["degrees_of_freedom"], 3);
    assert_eq!(r["curve_mobile"][0]["center"], json!([true, true, true]));
    assert_eq!(r["curve_mobile"][0]["normal"], json!([false, false, false]));
    ring["constraints"] = json!([]);
    let free = c.ok("spatial_dof", ring.clone());
    assert_eq!(free["degrees_of_freedom"], 6);
    assert_eq!(
        free["curve_mobile"][0]["normal"],
        json!([true, false, true])
    );
    assert_eq!(free["curve_mobile"][0]["radius"], true);
    ring["constraints"] = json!([{"kind":"ground_curve","curve":1},{"kind":"radius","curve":1}]);
    let fixed = c.ok("spatial_dof", ring);
    assert_eq!(fixed["degrees_of_freedom"], 0);
    assert_eq!(fixed["dependent_constraints"], json!([2]));
}
#[test]
fn noncoplanar_tangent_arcs() {
    let mut c = Client::new();
    let mut net = json!({"points_mm":[[10,0,0],[0,10,0],[10,10,10]],"lines":[],
 "curves":[{"kind":"arc","center_mm":[0,0,0],"normal":[0,0,2],"start":1,"end":2},
           {"kind":"arc","center_mm":[0,10,10],"normal":[0,1,0],"start":2,"end":3}],
 "constraints":[{"kind":"tangent_arcs","curves":[1,2]},{"kind":"equal_radius","curves":[1,2]}]});
    let r = c.ok("spatial_dof", net.clone());
    assert_eq!(r["intrinsic_rank"], 8);
    assert_eq!(r["rank_gains"], json!([2, 1]));
    assert_eq!(r["curve_mobile"][1]["sweep_deg"], 270.);
    assert_eq!(r["degrees_of_freedom"], 10);
    net["constraints"] = json!([{"kind":"ground_curve","curve":1}]);
    let fixed = c.ok("spatial_dof", net.clone());
    assert_eq!(fixed["degrees_of_freedom"], 5);
    assert_eq!(fixed["mobile"].as_array().unwrap().len(), 1);
    net["curves"][1]["normal"] = json!([0, -1, 0]);
    assert_eq!(
        c.ok("spatial_dof", net)["curve_mobile"][1]["sweep_deg"],
        90.
    );
}
#[test]
fn circular_incidence_and_invalid_inputs() {
    let mut c = Client::new();
    let mut net = json!({"points_mm":[[10,0,0],[-10,0,0],[0,10,0],[0,-10,0]],"lines":[[1,2],[3,4]],
 "curves":[{"kind":"arc","center_mm":[0,0,0],"normal":[0,0,1],"start":1,"end":2},{"kind":"circle","center_mm":[0,0,0],"normal":[0,0,1],"radius_mm":10}],
 "constraints":[{"kind":"on_curve","curve":1,"point":3},{"kind":"on_curve","curve":2,"point":4}]});
    let r = c.ok("spatial_dof", net.clone());
    assert_eq!(r["rank_gains"], json!([2, 2]));
    assert_eq!(r["curve_mobile"][0]["sweep_deg"], 180.);
    for rule in [
        json!({"kind":"on_curve","curve":1,"point":4}),
        json!({"kind":"on_curve","curve":1,"point":1}),
        json!({"kind":"curve_yz","curve":1}),
        json!({"kind":"radius","curve":0}),
        json!({"kind":"tangent","line":2,"curve":1}),
        json!({"kind":"tangent","line":1,"curve":1}),
        json!({"kind":"tangent_arcs","curves":[1,2]}),
        json!({"kind":"equal_radius","curves":[1,1]}),
    ] {
        net["constraints"] = json!([rule]);
        assert_eq!(
            c.call("spatial_dof", net.clone())["result"]["isError"],
            true,
            "{rule}"
        );
    }
    net["constraints"] = json!([]);
    for (field, value) in [
        ("normal", json!([0, 0, 0])),
        ("normal", json!([1, 0, 0])),
        ("start", json!(0)),
        ("end", json!(1)),
        ("center_mm", json!([1, 0, 0])),
    ] {
        let mut other = net.clone();
        other["curves"][0][field] = value;
        assert_eq!(c.call("spatial_dof", other)["result"]["isError"], true);
    }
}

#[test]
fn control_spline_handle_motion_and_completion() {
    let mut c = Client::new();
    let model: Value =
        serde_json::from_str(include_str!("../examples/spatial_spline.json")).unwrap();
    let mut net = model["steps"][0]["input"]["network"].clone();
    let plan = c.ok("spatial_dof", net.clone());
    assert_eq!(plan["variables"], 15);
    assert_eq!(plan["rank_gains"], json!([6, 2, 1]));
    assert_eq!(plan["degrees_of_freedom"], 6);
    let s = &plan["spline_mobile"][0];
    assert_eq!(s["start_direction_mobile"], false);
    assert_eq!(s["end_direction_mobile"], true);
    assert_eq!(s["start_direction"], json!([1., 0., 0.]));
    assert_eq!(
        s["controls"][1],
        json!({"point":3,"x":false,"y":false,"z":false})
    );
    assert_eq!(s["control_polygon_mm"], 40.);
    assert_eq!(plan["remaining_after_suggestions"], 0);
    net["constraints"]
        .as_array_mut()
        .unwrap()
        .extend(plan["suggestions"].as_array().unwrap().clone());
    let filled = c.ok("spatial_dof", net);
    assert_eq!(filled["degrees_of_freedom"], 0);
    assert_eq!(filled["dependent_constraints"], json!([]));
    assert_eq!(filled["spline_mobile"][0]["end_direction_mobile"], false);
}
#[test]
fn spline_tangent_pairs_and_arc() {
    let mut c = Client::new();
    let mut net = json!({"points_mm":[[1,0,0],[0,1,0],[-1,1,0],[-2,2,1],[-4,4,3],[-4,5,4]],
        "lines":[],"control_splines":[[4,3,2],[4,5,6]],
        "curves":[{"kind":"arc","start":1,"end":2,"normal":[0,0,1],"center_mm":[0,0,0]}],
        "constraints":[{"kind":"tangent_spline_arc","spline":1,"curve":1},{"kind":"tangent_splines","splines":[1,2]}]});
    let plan = c.ok("spatial_dof", net.clone());
    assert_eq!(plan["rank_gains"], json!([2, 2]));
    assert_eq!(plan["degrees_of_freedom"], 16);
    net["constraints"] = json!([{"kind":"ground_spline","spline":1},{"kind":"tangent_splines","splines":[2,1]},{"kind":"ground","point":3}]);
    let fixed = c.ok("spatial_dof", net);
    assert_eq!(fixed["rank_gains"], json!([9, 2, 0]));
    assert_eq!(fixed["dependent_constraints"], json!([3]));
    assert_eq!(fixed["spline_mobile"][1]["start_direction_mobile"], false);
}
#[test]
fn invalid_control_spline_inputs() {
    let mut c = Client::new();
    let mut example: Value =
        serde_json::from_str(include_str!("../examples/spatial_spline.json")).unwrap();
    let mut net = example["steps"][0]["input"]["network"].clone();
    for ids in [
        json!([[2, 3]]),
        json!([[2, 0, 5]]),
        json!([[2, 4, 6]]),
        json!([[2, 3, 4, 2]]),
        json!([[2, 3, 4], [4, 3, 2]]),
        json!([[2, 4, 5]]),
        json!([[3, 2, 4]]),
        json!([[2, 3, 1]]),
    ] {
        net["control_splines"] = ids;
        assert_eq!(
            c.call("spatial_dof", net.clone())["result"]["isError"],
            true,
            "{net}"
        );
    }
    example["steps"].as_array_mut().unwrap().push(json!({"op":"spatial_constraint","input":{"path":"ControlGuide","relation":"spline_length","first":{"kind":"control_spline","index":1}}}));
    rejected(&mut c, example["steps"].clone(), "fit-point spline");
}

#[test]
fn ipart_batch_validation() {
    let temp = tempfile::tempdir().unwrap();
    let dir = temp.path();
    let mut c = Client::with_keys(Some(dir));
    let first = json!({"snapshot":{"factory_file":dir.join("Plate.ipt"),"sha256":"f".repeat(64),"index":1,"member":"M6",
        "part_name":"PlateA","custom_factory":false,"cache_dir":dir.join("Parts"),"cells":[{"heading":"Part","value":"M6","custom":false,"valid":true}]},
        "request_id":"member-01"});
    let mut second = first.clone();
    second["snapshot"]["index"] = json!(2);
    second["snapshot"]["member"] = json!("M8");
    second["snapshot"]["part_name"] = json!("PlateB");
    second["request_id"] = json!("member-02");
    let req = json!({"reviews":[first,second]});
    let preview = c.ok("ipart_batch_plan", req.clone());
    assert_eq!(preview["ready"], 2);
    assert_eq!(preview["verified"], 0);
    assert_eq!(preview["can_execute"], true);
    assert!(!dir.join("Parts").exists());
    assert_eq!(preview, c.ok("ipart_batch_plan", req.clone()));
    let reverse = c.ok("ipart_batch_plan", json!({"reviews":[second,first]}));
    assert_ne!(preview["fingerprint"], reverse["fingerprint"]);
    for (selector, value) in [
        ("/request_id", json!("member-01")),
        ("/snapshot/sha256", json!("e".repeat(64))),
        ("/snapshot/factory_file", json!(dir.join("Other.ipt"))),
        ("/snapshot/index", json!(1)),
        ("/snapshot/part_name", json!("platea.IPT")),
        ("/snapshot/cells/0/valid", json!(false)),
    ] {
        let mut bad = req.clone();
        *bad["reviews"][1].pointer_mut(selector).unwrap() = value;
        assert_eq!(
            c.call("ipart_batch_plan", bad)["result"]["isError"],
            true,
            "{selector}"
        );
    }
    for size in [0, 17] {
        assert_eq!(
            c.call(
                "ipart_batch_plan",
                json!({"reviews":vec![first.clone();size]})
            )["result"]["isError"],
            true
        );
    }
    std::fs::create_dir(dir.join("Parts")).unwrap();
    let dest = dir.join("Parts/PlateB.ipt");
    std::fs::write(&dest, b"existing").unwrap();
    let blocked = c.ok("ipart_batch_plan", req);
    assert_eq!(blocked["blocked"], 1);
    assert_eq!(blocked["can_execute"], false);
    assert_ne!(preview["fingerprint"], blocked["fingerprint"]);
    assert_eq!(std::fs::read(dest).unwrap(), b"existing");
}

mod repair74 {
    use super::*;

    const MESH: &str = "mesh_repair";
    const PARTITION: &str = "mesh_partition";
    const SCAN: &str = "import_openings";
    const REGIONS: &str = "import_patch_regions";
    const STITCH: &str = "import_stitch_plan";
    const EDIT: &str = "repair_import";
    const EXPORT: &str = "repair_import_export";

    fn schema<'a>(list: &'a Value, action: &str) -> &'a Value {
        let name = format!("inventor_{action}");
        let mut matches = list["result"]["tools"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|t| t["name"] == name);
        let item = matches.next().unwrap_or_else(|| panic!("Missing {name}"));
        assert!(matches.next().is_none(), "Duplicate {name}");
        assert_eq!(
            item["annotations"]["readOnlyHint"] == true,
            matches!(action, MESH | PARTITION | SCAN | REGIONS | STITCH)
        );
        let schema = &item["inputSchema"];
        assert_eq!(schema["additionalProperties"], false);
        schema
    }

    #[test]
    fn mesh_review_keeps_loop_confirmation_optional_and_typed() {
        let list = Client::new().request("tools/list", json!({}));
        let schema = schema(&list, MESH);
        let fields = schema["properties"].as_object().unwrap();
        let required = schema["required"].as_array().unwrap();
        assert_eq!(fields.len(), 6);
        assert_eq!(required.len(), 2);
        for key in ["input", "max_perimeter_mm"] {
            assert!(required.contains(&json!(key)));
        }
        assert_eq!(fields["input"]["$ref"], "#/$defs/MeshInput");
        assert_eq!(fields["max_perimeter_mm"]["type"], "number");
        for key in ["weld_mm", "planarity_mm"] {
            assert_eq!(fields[key]["type"], json!(["number", "null"]));
        }
        assert_eq!(fields["fingerprint"]["type"], json!(["string", "null"]));
        assert_eq!(fields["fill_loops"]["type"], json!(["array", "null"]));
        assert_eq!(fields["fill_loops"]["items"]["type"], "integer");
        let inputs = schema["$defs"]["MeshInput"]["oneOf"].as_array().unwrap();
        assert_eq!(inputs.len(), 4);
        for kind in ["triangles", "file", "part", "shape"] {
            let variant = inputs
                .iter()
                .find(|v| v["properties"]["kind"]["const"] == kind)
                .unwrap();
            assert_eq!(variant["additionalProperties"], false);
        }
    }

    #[test]
    fn discovery_and_partition_use_read_only_schemas() {
        let list = Client::new().request("tools/list", json!({}));
        let scan = schema(&list, SCAN);
        assert_eq!(schema(&list, REGIONS), scan);
        assert_eq!(schema(&list, STITCH), scan);
        assert_eq!(scan["required"], json!(["document_id"]));
        assert_eq!(scan["properties"].as_object().unwrap().len(), 1);
        assert_eq!(scan["properties"]["document_id"]["type"], "string");
        // Only partition accepts shell ownership. Everything else, including
        // all nested mesh inputs, stays identical to single-shell repair.
        let single = schema(&list, MESH);
        let split = schema(&list, PARTITION);
        assert_eq!(split["$defs"], single["$defs"]);
        assert_eq!(split["required"], single["required"]);
        let fields = split["properties"].as_object().unwrap();
        assert_eq!(fields.len(), 10);
        for key in ["infer_regions", "infer_mixed_rims"] {
            assert_eq!(fields[key]["type"], json!(["boolean", "null"]));
            assert!(single["properties"].get(key).is_none());
        }
        for (key, value) in single["properties"].as_object().unwrap() {
            assert_eq!(&fields[key], value);
        }
        assert_eq!(fields["nested_voids"]["type"], json!(["boolean", "null"]));
        let group = &fields["region_faces"];
        assert_eq!(group["type"], json!(["array", "null"]));
        assert_eq!(group["items"]["type"], "array");
        assert_eq!(group["items"]["items"]["type"], "integer");
    }

    #[test]
    fn native_review_distinguishes_commit_from_guarded_export() {
        let list = Client::new().request("tools/list", json!({}));
        for action in [EDIT, EXPORT] {
            let schema = schema(&list, action);
            let fields = schema["properties"].as_object().unwrap();
            let required = schema["required"].as_array().unwrap();
            let export = action == EXPORT;
            assert_eq!(fields.len(), if export { 4 } else { 5 });
            assert_eq!(required.len(), if export { 4 } else { 3 });
            for key in ["document_id", "repair", "expected_volume_mm3"] {
                assert!(required.contains(&json!(key)));
            }
            assert_eq!(fields["document_id"]["type"], "string");
            assert_eq!(fields["expected_volume_mm3"]["type"], "number");
            assert_eq!(fields["repair"]["$ref"], "#/$defs/ImportRepairAction");
            assert_eq!(required.contains(&json!("expected_identity")), export);
            if export {
                assert_eq!(fields["expected_identity"]["type"], "string");
                assert!(!fields.contains_key("commit"));
            } else {
                assert_eq!(
                    fields["expected_identity"]["type"],
                    json!(["string", "null"])
                );
                assert_eq!(fields["commit"]["type"], "boolean");
                assert_eq!(fields["commit"]["default"], false);
            }
            let actions = schema["$defs"]["ImportRepairAction"]["oneOf"]
                .as_array()
                .unwrap();
            assert_eq!(actions.len(), 5);
            for (kind, limit, count) in [
                ("cap", "max_perimeter_mm", 2),
                ("cap_openings", "max_perimeter_mm", 5),
                ("cap_regions", "max_perimeter_mm", 5),
                ("stitch_sheets", "max_perimeter_mm", 7),
                ("heal_faces", "max_area_mm2", 3),
            ] {
                let change = actions
                    .iter()
                    .find(|v| v["properties"]["kind"]["const"] == kind)
                    .unwrap();
                assert_eq!(change["additionalProperties"], false);
                let props = change["properties"].as_object().unwrap();
                let required = change["required"].as_array().unwrap();
                assert_eq!(props.len(), count);
                assert_eq!(required.len(), props.len());
                assert!(props.keys().all(|key| required.contains(&json!(key))));
                assert_eq!(props[limit]["type"], "number");
                if matches!(kind, "cap_regions" | "stitch_sheets") {
                    assert_eq!(props["max_total_area_mm2"]["type"], "number");
                    if kind == "stitch_sheets" {
                        assert_eq!(props["expected_bases"]["type"], "integer");
                        assert_eq!(props["expected_seams"]["type"], "integer");
                        assert_eq!(props["plan_sha256"]["type"], "string");
                    } else {
                        assert_eq!(props["expected_openings"]["type"], "integer");
                    }
                    let loops = &props["patch_loops"];
                    assert_eq!(loops["type"], "array");
                    assert_eq!(loops["items"]["type"], "array");
                    assert_eq!(loops["items"]["items"]["type"], "integer");
                }
                if kind == "cap_openings" {
                    assert_eq!(props["max_total_area_mm2"]["type"], "number");
                    assert_eq!(props["expected_openings"]["type"], "integer");
                    assert_eq!(props["fill_openings"]["type"], "array");
                    assert_eq!(props["fill_openings"]["items"]["type"], "integer");
                }
                if kind == "heal_faces" {
                    assert_eq!(props["faces"]["type"], "array");
                    assert_eq!(props["faces"]["items"]["type"], "integer");
                }
            }
        }
    }

    // Exercise only deserialization failures. No valid document or COM call is needed.
    fn reject(c: &mut Client, action: &str, bad: Value) {
        let r = c.call(action, bad);
        assert_eq!(r["result"]["isError"], true, "{action} {r}");
        let text = r["result"]["content"][0]["text"].as_str().unwrap();
        assert!(text.contains("deserialize parameters"), "{action} {r}");
    }

    fn missing(c: &mut Client, action: &str, base: &Value) {
        for key in base.as_object().unwrap().keys() {
            let mut bad = base.clone();
            bad.as_object_mut().unwrap().remove(key).unwrap();
            reject(c, action, bad);
        }
    }

    #[test]
    fn mesh_rejects_untyped_rims_and_unknown_inputs() {
        let mut c = Client::new();
        let input = json!({"kind":"triangles","triangles_mm":[[[0,0,0],[1,0,0],[0,1,0]]]});
        let base = json!({"input":input,"max_perimeter_mm":10.0});
        for action in [MESH, PARTITION] {
            missing(&mut c, action, &base);
            for (key, value) in [
                (
                    "input",
                    json!({"kind":"triangles","triangles_mm":[],"force":true}),
                ),
                (
                    "input",
                    json!({"kind":"part","source":{"document_id":"offline"},"body":"1"}),
                ),
                ("max_perimeter_mm", json!("10")),
                ("planarity_mm", json!(true)),
                ("weld_mm", json!([1])),
                ("fill_loops", json!([1, "2"])),
                ("fill_loops", json!([1.5])),
                ("fingerprint", json!(12)),
                ("commit", json!(true)),
            ] {
                let mut bad = base.clone();
                bad[key] = value;
                reject(&mut c, action, bad);
            }
        }
    }

    #[test]
    fn discovery_rejects_missing_ids_and_edit_parameters() {
        let mut c = Client::new();
        for bad in [
            json!({}),
            json!({"document_id":true}),
            json!({"document_id":null}),
            json!({"document_id":"offline","fill_openings":[1]}),
            json!({"document_id":"offline","commit":true}),
            json!({"document_id":"offline","path":"replacement.ipt"}),
        ] {
            reject(&mut c, STITCH, bad.clone());
            reject(&mut c, REGIONS, bad.clone());
            reject(&mut c, SCAN, bad);
        }
    }

    #[test]
    fn stitch_sheets_requires_typed_plan_counts_loops_and_limits() {
        let mut c = Client::new();
        for action in [EDIT, EXPORT] {
            let mut base = json!({
                "document_id":"offline","expected_volume_mm3":1000.0,
                "repair":{"kind":"stitch_sheets","expected_bases":4,"expected_seams":4,
                    "plan_sha256":"b".repeat(64),"patch_loops":[[1],[2]],
                    "max_perimeter_mm":40.0,"max_total_area_mm2":200.0}
            });
            if action == EXPORT {
                base["expected_identity"] = json!("a".repeat(64));
            }
            for key in base["repair"].as_object().unwrap().keys() {
                let mut bad = base.clone();
                bad["repair"].as_object_mut().unwrap().remove(key).unwrap();
                reject(&mut c, action, bad);
            }
            for (key, value) in [
                ("expected_bases", json!("4")),
                ("expected_seams", json!(4.5)),
                ("plan_sha256", json!(123)),
                ("patch_loops", json!([1, 2])),
                ("patch_loops", json!([[1], ["2"]])),
                ("patch_loops", json!([[1.5]])),
                ("max_perimeter_mm", Value::Null),
                ("max_total_area_mm2", json!("200")),
                ("expected_openings", json!(2)),
                ("join_tolerance_mm", json!(0.5)),
            ] {
                let mut bad = base.clone();
                bad["repair"][key] = value;
                reject(&mut c, action, bad);
            }
        }
    }

    #[test]
    fn outer_and_inner_loops_have_strict_request_types() {
        let mut c = Client::new();
        for action in [EDIT, EXPORT] {
            let mut base = json!({
                "document_id":"offline","expected_volume_mm3":848.23,
                "repair":{"kind":"cap_regions","expected_openings":2,
                    "patch_loops":[[2,1]],"max_perimeter_mm":40.0,"max_total_area_mm2":85.0}
            });
            if action == EXPORT {
                base["expected_identity"] = json!("a".repeat(64));
            }
            for key in base["repair"].as_object().unwrap().keys() {
                let mut bad = base.clone();
                bad["repair"].as_object_mut().unwrap().remove(key).unwrap();
                reject(&mut c, action, bad);
            }
            for (key, value) in [
                ("expected_openings", json!(2.0)),
                ("patch_loops", json!([1, 2])),
                ("patch_loops", json!([[1, "2"]])),
                ("patch_loops", json!([[1.1, 2]])),
                ("patch_loops", json!([[1], null])),
                ("patch_loops", json!([{"outer":1,"hole_ids":[2]}])),
                ("max_perimeter_mm", Value::Null),
                ("max_total_area_mm2", json!("85")),
                ("fill_openings", json!([1, 2])),
                ("allow_overlap", json!(true)),
            ] {
                let mut bad = base.clone();
                bad["repair"][key] = value;
                reject(&mut c, action, bad);
            }
        }
    }

    #[test]
    fn native_multi_cap_requires_typed_limits_and_opening_ids() {
        let mut c = Client::new();
        for action in [EDIT, EXPORT] {
            let mut base = json!({
                "document_id":"offline","expected_volume_mm3":1200.0,
                "repair":{"kind":"cap_openings","expected_openings":2,
                    "fill_openings":[1,2],"max_perimeter_mm":45.0,"max_total_area_mm2":241.0}
            });
            if action == EXPORT {
                base["expected_identity"] = json!("a".repeat(64));
            }
            for key in base["repair"].as_object().unwrap().keys() {
                let mut bad = base.clone();
                bad["repair"].as_object_mut().unwrap().remove(key).unwrap();
                reject(&mut c, action, bad);
            }
            for (key, value) in [
                ("expected_openings", json!("2")),
                ("expected_openings", json!(1.5)),
                ("fill_openings", json!(1)),
                ("fill_openings", json!([1, "2"])),
                ("fill_openings", json!([1, 2.5])),
                ("max_perimeter_mm", json!("45")),
                ("max_total_area_mm2", Value::Null),
                ("faces", json!([1])),
                ("force", json!(true)),
            ] {
                let mut bad = base.clone();
                bad["repair"][key] = value;
                reject(&mut c, action, bad);
            }
        }
    }

    #[test]
    fn native_rejects_incomplete_actions_and_output_overrides() {
        let mut c = Client::new();
        for action in [EDIT, EXPORT] {
            let mut base = json!({
                "document_id":"offline","expected_volume_mm3":1000.0,
                "repair":{"kind":"cap","max_perimeter_mm":40.0}
            });
            if action == EXPORT {
                base["expected_identity"] = json!("a".repeat(64));
            }
            missing(&mut c, action, &base);
            for (key, value) in [
                ("document_id", json!(1)),
                ("expected_volume_mm3", json!("1000")),
                ("expected_identity", json!(true)),
                ("repair", json!({"kind":"cap"})),
                (
                    "repair",
                    json!({"kind":"cap","max_perimeter_mm":40,"faces":[1]}),
                ),
                ("repair", json!({"kind":"heal_faces","faces":[1]})),
                ("repair", json!({"kind":"heal_faces","max_area_mm2":20})),
                (
                    "repair",
                    json!({"kind":"heal_faces","max_area_mm2":20,"faces":[1,2.5]}),
                ),
                (
                    "repair",
                    json!({"kind":"heal_faces","max_area_mm2":20,"faces":[1],"force":true}),
                ),
                ("path", json!("replacement.ipt")),
                ("overwrite", json!(true)),
                ("commit", json!("true")),
            ] {
                let mut bad = base.clone();
                bad[key] = value;
                reject(&mut c, action, bad);
            }
            if action == EXPORT {
                for value in [true, false] {
                    let mut bad = base.clone();
                    bad["commit"] = json!(value);
                    reject(&mut c, action, bad);
                }
                base["expected_identity"] = Value::Null;
                reject(&mut c, action, base);
            }
        }
    }
}

mod rebind73 {
    use super::*;

    const EXPORT: &str = "rebind_extrusion_export";
    const COMMON: [&str; 5] = [
        "document_id",
        "geometry_version",
        "feature",
        "sketch",
        "expected_volume_mm3",
    ];

    fn tool<'a>(list: &'a Value, action: &str) -> &'a Value {
        let name = format!("inventor_{action}");
        let mut matches = list["result"]["tools"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|t| t["name"] == name);
        let item = matches.next().unwrap_or_else(|| panic!("Missing {name}"));
        assert!(matches.next().is_none(), "Duplicate {name}");
        item
    }

    #[test]
    fn export_discloses_projected_profile_and_private_reopen() {
        let list = Client::new().request("tools/list", json!({}));
        let item = tool(&list, EXPORT);
        let description = item["description"].as_str().unwrap().to_lowercase();
        for term in ["extrusion", "profile", "project", "private", "reopen"] {
            assert!(description.contains(term), "Missing {term}: {description}");
        }
        assert_ne!(item["annotations"]["readOnlyHint"], true);
    }

    #[test]
    fn export_requires_review_while_preview_keeps_optional_commit() {
        let list = Client::new().request("tools/list", json!({}));
        for action in ["rebind_extrusion", EXPORT] {
            let schema = &tool(&list, action)["inputSchema"];
            let fields = schema["properties"].as_object().unwrap();
            let required = schema["required"].as_array().unwrap();
            let export = action == EXPORT;
            assert_eq!(schema["additionalProperties"], false);
            assert_eq!(fields.len(), if export { 6 } else { 7 });
            assert_eq!(required.len(), if export { 6 } else { 5 });
            for key in COMMON {
                assert!(
                    required.contains(&json!(key)),
                    "{action} must require {key}"
                );
                let kind = match key {
                    "expected_volume_mm3" => "number",
                    _ => "string",
                };
                assert_eq!(fields[key]["type"], kind);
            }
            assert_eq!(required.contains(&json!("expected_identity")), export);
            let identity = &fields["expected_identity"]["type"];
            if export {
                assert_eq!(identity, "string");
                assert!(!fields.contains_key("commit"));
            } else {
                assert_eq!(identity, &json!(["string", "null"]));
                assert_eq!(fields["commit"]["type"], "boolean");
                assert_eq!(fields["commit"]["default"], false);
            }
        }
    }

    // Send only requests that fail deserialization, before the COM connection.
    fn payload() -> Value {
        json!({
            "document_id":"offline","geometry_version":"version",
            "feature":"Boss","sketch":"Contour","expected_volume_mm3":1500.0,
            "expected_identity":"a".repeat(64)
        })
    }

    fn reject(c: &mut Client, bad: Value) {
        let r = c.call(EXPORT, bad);
        assert_eq!(r["result"]["isError"], true, "{r}");
        let text = r["result"]["content"][0]["text"].as_str().unwrap();
        assert!(text.contains("deserialize parameters"), "{r}");
    }

    #[test]
    fn export_rejects_missing_inputs_and_commit_overrides() {
        let mut c = Client::new();
        for key in COMMON.into_iter().chain(["expected_identity"]) {
            let mut bad = payload();
            bad.as_object_mut().unwrap().remove(key).unwrap();
            reject(&mut c, bad);
        }
        for value in [true, false] {
            let mut bad = payload();
            bad["commit"] = json!(value);
            reject(&mut c, bad);
        }
    }

    #[test]
    fn export_rejects_type_coercion_and_unreviewed_output_paths() {
        let mut c = Client::new();
        for (key, value) in [
            ("document_id", json!(1)),
            ("geometry_version", json!(false)),
            ("feature", json!(["Boss"])),
            ("sketch", json!({"name":"Contour"})),
            ("expected_volume_mm3", json!("1500")),
            ("expected_identity", Value::Null),
            ("expected_identity", json!(123)),
            ("path", json!("replacement.ipt")),
            ("overwrite", json!(true)),
        ] {
            let mut bad = payload();
            bad[key] = value;
            reject(&mut c, bad);
        }
    }
}

mod affine_bodies72 {
    use super::*;

    const ACTIONS: [&str; 3] = ["plan", "trial", "export"];
    const VECTORS: [&str; 4] = ["center_mm", "axis", "x_direction", "factors"];

    fn tool<'a>(list: &'a Value, action: &str) -> &'a Value {
        let name = format!("inventor_affine_bodies_{action}");
        let mut matches = list["result"]["tools"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|t| t["name"] == name);
        let result = matches.next().unwrap_or_else(|| panic!("Missing {name}"));
        assert!(matches.next().is_none(), "Duplicate {name}");
        result
    }

    #[test]
    fn startup_identifies_scope_and_write_behavior() {
        let list = Client::new().request("tools/list", json!({}));
        for (action, terms) in [
            ("plan", ["scaling", "shear", "fixed point"]),
            ("trial", ["reopen", "discard", "step translator"]),
            ("export", ["independent", "new ipt", "external links"]),
        ] {
            let item = tool(&list, action);
            let description = item["description"].as_str().unwrap().to_lowercase();
            for term in terms {
                assert!(
                    description.contains(term),
                    "{action} lacks {term}: {description}"
                );
            }
            let annotations = &item["annotations"];
            assert_eq!(annotations["readOnlyHint"] == true, action != "export");
            assert_eq!(annotations["destructiveHint"] == true, action == "export");
        }
    }

    #[test]
    fn shared_map_schema_requires_three_coordinates_and_reviewed_writes() {
        let list = Client::new().request("tools/list", json!({}));
        for action in ACTIONS {
            let schema = &tool(&list, action)["inputSchema"];
            let fields = schema["properties"].as_object().unwrap();
            let required = schema["required"].as_array().unwrap();
            let reviewed = action != "plan";
            assert_eq!(schema["additionalProperties"], false);
            assert_eq!(fields.len(), if reviewed { 4 } else { 3 });
            assert_eq!(required.len(), fields.len());
            assert!(fields.keys().all(|key| required.contains(&json!(key))));
            assert_eq!(fields["document_id"]["type"], "string");
            assert_eq!(fields["bodies"]["type"], "array");
            assert_eq!(fields["bodies"]["items"]["type"], "integer");
            assert_eq!(fields["transform"]["$ref"], "#/$defs/AffineMap");
            assert_eq!(fields.contains_key("fingerprint"), reviewed);
            if reviewed {
                assert_eq!(fields["fingerprint"]["type"], "string");
            }
            let map = &schema["$defs"]["AffineMap"];
            let vectors = map["properties"].as_object().unwrap();
            let required = map["required"].as_array().unwrap();
            assert_eq!(map["additionalProperties"], false);
            assert_eq!(vectors.len(), VECTORS.len() + 1);
            assert_eq!(required.len(), VECTORS.len());
            for key in VECTORS.into_iter().chain(["shear"]) {
                let field = &vectors[key];
                assert_eq!(required.contains(&json!(key)), key != "shear");
                if key == "shear" {
                    assert_eq!(field["type"], json!(["array", "null"]));
                } else {
                    assert_eq!(field["type"], "array");
                }
                assert_eq!(field["minItems"], 3);
                assert_eq!(field["maxItems"], 3);
                assert_eq!(field["items"]["type"], "number");
            }
        }
    }

    // Only send malformed requests. Semantic checks on well-typed inputs
    // belong to unit tests and the separate Inventor desktop acceptance run.
    fn payload(action: &str) -> Value {
        let mut p = json!({
            "document_id":"offline","bodies":[2,1],
            "transform":{"center_mm":[-3.25,14,9],"axis":[2,3,-4],
                "x_direction":[1,0,0],"factors":[0.65,1.35,1.7]}
        });
        if action != "plan" {
            p["fingerprint"] = json!("a".repeat(64));
        }
        p
    }
    fn reject(c: &mut Client, action: &str, bad: Value) {
        let r = c.call(&format!("affine_bodies_{action}"), bad);
        assert_eq!(r["result"]["isError"], true, "{action} {r}");
        let text = r["result"]["content"][0]["text"].as_str().unwrap();
        assert!(text.contains("deserialize parameters"), "{action} {r}");
    }

    #[test]
    fn rejects_missing_fields_and_untyped_selections_before_dispatch() {
        let mut c = Client::new();
        for action in ACTIONS {
            let base = payload(action);
            for key in base.as_object().unwrap().keys() {
                let mut bad = base.clone();
                bad.as_object_mut().unwrap().remove(key);
                reject(&mut c, action, bad);
            }
            for (key, value) in [
                ("bodies", json!(2)),
                ("bodies", json!([1, "2"])),
                ("bodies", json!([1, 2.5])),
                ("bodies", json!([2147483648_i64])),
                ("document_id", json!(true)),
                (
                    "fingerprint",
                    if action == "plan" {
                        json!("a".repeat(64))
                    } else {
                        json!(42)
                    },
                ),
                ("overwrite", json!(true)),
            ] {
                let mut bad = base.clone();
                bad[key] = value;
                reject(&mut c, action, bad);
            }
        }
    }

    #[test]
    fn rejects_incomplete_or_ambiguous_local_maps_before_dispatch() {
        let mut c = Client::new();
        for action in ACTIONS {
            let base = payload(action);
            for key in VECTORS {
                let mut bad = base.clone();
                bad["transform"].as_object_mut().unwrap().remove(key);
                reject(&mut c, action, bad);
            }
            for key in VECTORS.into_iter().chain(["shear"]) {
                for value in [json!([1, 2]), json!([1, 2, 3, 4]), json!([1, "2", 3])] {
                    let mut bad = base.clone();
                    bad["transform"][key] = value;
                    reject(&mut c, action, bad);
                }
            }
            let mut ambiguous = base;
            ambiguous["transform"]["matrix"] = json!([[1, 0, 0], [0, 1, 0], [0, 0, 1]]);
            reject(&mut c, action, ambiguous);
        }
    }
}

mod ipart_multi_batch {
    use super::*;
    use std::{fs, path::Path};

    const PLAN: &str = "ipart_multi_batch_plan";
    const CREATE: &str = "ipart_multi_batch_create";

    fn standard(dir: &Path, factory: &str, row: usize) -> Value {
        let member = format!("{factory}{row}");
        json!({
            "snapshot": {
                "factory_file":dir.join(format!("{factory}.ipt")),
                "sha256":file_digest(factory.as_bytes()),"index":row,
                "member":member,"part_name":member,"custom_factory":false,
                "cache_dir":dir.join(format!("{factory}-cache")),
                "cells":[{"heading":"Part","value":member,"custom":false,"valid":true}]
            },
            "request_id":format!("order-{factory}-{row}")
        })
    }

    fn interleaved(dir: &Path) -> Value {
        let mut pin = standard(dir, "Pin", 1);
        pin["snapshot"]["custom_factory"] = json!(true);
        pin["snapshot"]["cache_dir"] = Value::Null;
        pin["snapshot"]["cells"] = json!([
            {"heading":"Length","value":"10 mm","custom":true,"valid":true},
            {"heading":"Width","value":"3 mm","custom":true,"valid":true}
        ]);
        pin["name"] = json!("Short");
        // Two different members from the exact same custom factory row.
        let mut long = pin.clone();
        long["request_id"] = json!("order-Pin-long");
        long["name"] = json!("Long");
        long["overrides"] = json!([{"column":2,"value":"4 mm"},{"column":1,"value":"25 mm"}]);
        json!({"reviews":[standard(dir, "Rotor", 1),pin,standard(dir, "Rotor", 2),long]})
    }

    #[test]
    fn schema_separates_preview_and_creation() {
        let mut c = Client::new();
        let list = c.request("tools/list", json!({}));
        let tools = list["result"]["tools"].as_array().unwrap();
        for (name, create) in [(PLAN, false), (CREATE, true)] {
            let full = format!("inventor_{name}");
            let t = tools.iter().find(|t| t["name"] == full).unwrap();
            assert_eq!(t["annotations"]["readOnlyHint"] == true, !create);
            assert_eq!(t["annotations"]["destructiveHint"] == true, create);
            let schema = &t["inputSchema"];
            assert_eq!(schema["additionalProperties"], false);
            let properties = schema["properties"].as_object().unwrap();
            let required = schema["required"].as_array().unwrap();
            assert_eq!(properties.len(), if create { 2 } else { 1 });
            assert_eq!(required.len(), properties.len());
            assert!(required.contains(&json!("reviews")));
            assert_eq!(required.contains(&json!("fingerprint")), create);
            assert_eq!(properties["reviews"]["type"], "array");
            assert_eq!(properties["reviews"]["minItems"], 2);
            assert_eq!(properties["reviews"]["maxItems"], 16);
            assert_eq!(
                properties["reviews"]["items"]["$ref"],
                "#/$defs/IPartReview"
            );
            assert_eq!(
                schema["$defs"]["IPartReview"]["additionalProperties"],
                false
            );
            if create {
                assert_eq!(properties["fingerprint"]["type"], "string");
            }
        }
        // Neither invalid payload can invoke a native writer.
        let tmp = tempfile::tempdir().unwrap();
        let mut args = interleaved(tmp.path());
        let missing = c.call(CREATE, args.clone());
        assert!(missing["error"].is_object() || missing["result"]["isError"] == true);
        args["fingerprint"] = json!("0".repeat(64));
        let extra = c.call(PLAN, args);
        assert!(extra["error"].is_object() || extra["result"]["isError"] == true);
    }

    #[test]
    fn preserves_review_order_and_groups_rows_per_factory() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let mut c = Client::with_keys(Some(dir));
        let mut req = interleaved(dir);
        let p = c.ok(PLAN, req.clone());
        assert_eq!(p, c.ok(PLAN, req.clone()));
        assert_eq!(p["factory_count"], 2);
        assert_eq!(p["factories"].as_array().unwrap().len(), 2);
        assert_eq!(p["factories"][0]["items"], json!([1, 3]));
        assert_eq!(p["factories"][1]["items"], json!([2, 4]));
        assert_eq!(p["ready"], 4);
        assert_eq!(p["verified"], 0);
        assert_eq!(p["blocked"], 0);
        assert_eq!(p["can_execute"], true);
        assert_eq!(p["members"].as_array().unwrap().len(), 4);
        for (i, review) in req["reviews"].as_array().unwrap().iter().enumerate() {
            let member = &p["members"][i];
            let snapshot = &review["snapshot"];
            let factory = &p["factories"][i % 2];
            for field in ["factory_file", "sha256", "custom_factory", "cache_dir"] {
                assert_eq!(factory[field], snapshot[field], "{field}");
            }
            assert_eq!(member["item"], i + 1);
            assert_eq!(member["factory_file"], snapshot["factory_file"]);
            assert_eq!(member["row"], snapshot["index"]);
            assert_eq!(member["member"], snapshot["member"]);
            assert_eq!(member["request_id"], review["request_id"]);
            assert_eq!(member["state"], "ready");
            let single = c.ok("ipart_plan", review.clone());
            for field in [
                "path",
                "fingerprint",
                "custom_factory",
                "ordered_custom_values",
                "native_defaults",
            ] {
                assert_eq!(member[field], single[field], "{field}");
            }
        }
        assert_eq!(p["members"][1]["native_defaults"], true);
        assert_eq!(
            p["members"][3]["ordered_custom_values"],
            json!(["25 mm", "4 mm"])
        );
        // Both factories keep their own original row order. Only the interleaving changes.
        req["reviews"].as_array_mut().unwrap().swap(1, 2);
        let regrouped = c.ok(PLAN, req);
        assert_eq!(regrouped["factories"][0]["items"], json!([1, 2]));
        assert_ne!(p["fingerprint"], regrouped["fingerprint"]);
        assert!(fs::read_dir(dir).unwrap().next().is_none());
    }

    #[test]
    fn checks_batch_size_and_conflicts_across_factories() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let mut c = Client::with_keys(Some(dir));
        let req = interleaved(dir);
        let rows = (0..17)
            .map(|i| standard(dir, ["Rotor", "Pin"][i % 2], i / 2 + 1))
            .collect::<Vec<_>>();
        for n in [2, 16] {
            let p = c.ok(PLAN, json!({"reviews":&rows[..n]}));
            assert_eq!(p["ready"], n);
        }
        let mut reject = |args: Value, case: &str| {
            let r = c.call(PLAN, args);
            assert_eq!(r["result"]["isError"], true, "{case}: {r}");
        };
        for n in [0, 1, 17] {
            reject(json!({"reviews":&rows[..n]}), "batch size");
        }
        reject(json!({"reviews":[rows[0],rows[2]]}), "single factory");
        for (ptr, value) in [
            ("/2/snapshot/sha256", json!("a".repeat(64))),
            ("/2/snapshot/cache_dir", json!(dir.join("Other"))),
            ("/2/snapshot/factory_file", json!(dir.join("ROTOR.IPT"))),
            ("/2/snapshot/index", json!(1)),
            ("/3/snapshot/cells/0/value", json!("11 mm")),
            ("/3/overrides/1/value", json!("=A1")),
            ("/3/snapshot/cells/0/valid", json!(false)),
            ("/1/request_id", json!("order-Rotor-1")),
            ("/1/request_id", json!("ORDER-ROTOR-1")),
        ] {
            let mut bad = req.clone();
            *bad["reviews"].pointer_mut(ptr).unwrap() = value;
            reject(bad, ptr);
        }
        // Distinct factories may share a cache but never the same destination.
        for (cache, name) in [("Rotor-cache", "Rotor1"), ("ROTOR-CACHE", "rotor1.IPT")] {
            let mut other = rows[1].clone();
            other["snapshot"]["cache_dir"] = json!(dir.join(cache));
            other["snapshot"]["part_name"] = json!(name);
            reject(json!({"reviews":[rows[0],other]}), "duplicate destination");
        }
        // An earlier output must not replace a later input, or vice versa.
        let mut conflict = rows[0].clone();
        conflict["snapshot"]["cache_dir"] = json!(dir);
        conflict["snapshot"]["part_name"] = json!("PIN.ipt");
        reject(json!({"reviews":[conflict,rows[1]]}), "later factory");
        reject(json!({"reviews":[rows[1],conflict]}), "earlier factory");
        assert!(fs::read_dir(dir).unwrap().next().is_none());
    }

    #[test]
    fn detects_stale_outputs_and_receipts_without_writing() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path();
        let mut c = Client::with_keys(Some(dir));
        let req = interleaved(dir);
        let mut plan = || c.ok(PLAN, req.clone());
        let fresh = plan();
        let review = &req["reviews"][2];
        let token = fresh["members"][2]["fingerprint"].as_str().unwrap();
        let output = dir.join("Rotor-cache").join("Rotor2.ipt");
        assert_eq!(fresh["members"][2]["path"], json!(output));
        fs::create_dir(output.parent().unwrap()).unwrap();
        let lock = output.with_extension("ipt.mcp-lock");
        fs::write(&lock, b"reserved").unwrap();
        let reserved = plan();
        assert_eq!(reserved["members"][2]["state"], "blocked");
        assert_eq!(fs::read(&lock).unwrap(), b"reserved");
        fs::remove_file(lock).unwrap();
        let bytes = b"synthetic iPart member";
        fs::write(&output, bytes).unwrap();
        let blocked = plan();
        assert_eq!(blocked["blocked"], 1);
        assert_eq!(blocked["can_execute"], false);
        assert_ne!(blocked["fingerprint"], fresh["fingerprint"]);
        let id = review["request_id"].as_str().unwrap();
        let job = dir
            .join("ipart")
            .join(format!("play-{}", file_digest(id.as_bytes())));
        fs::create_dir_all(&job).unwrap();
        let key = job.join("fingerprint");
        fs::write(&key, token).unwrap();
        assert_eq!(plan()["members"][2]["state"], "blocked");
        let receipt = job.join("completed.json");
        let record = json!({"cached":false, "directory":job, "output":{
            "path":output,"sha256":file_digest(bytes),"health":11778,"linked":true,
            "factory_file":review["snapshot"]["factory_file"],"row":2,"member":"Rotor2","custom":false,
            "custom_input":[]
        }});
        let encoded = serde_json::to_vec(&record).unwrap();
        fs::write(&receipt, &encoded).unwrap();
        let resume = plan();
        assert_eq!(resume["ready"], 3);
        assert_eq!(resume["verified"], 1);
        assert_eq!(resume["blocked"], 0);
        assert_eq!(resume["can_execute"], true);
        assert_eq!(resume["members"][2]["state"], "verified");
        assert_eq!(resume["members"][2]["sha256"], file_digest(bytes));
        assert_ne!(resume["fingerprint"], fresh["fingerprint"]);
        fs::write(&key, "0".repeat(64)).unwrap();
        assert_eq!(plan()["members"][2]["state"], "blocked");
        fs::write(&key, token).unwrap();
        // The correct job token and output hash alone cannot prove ownership.
        for (field, foreign) in [
            ("factory_file", json!(dir.join("Pin.ipt"))),
            ("row", json!(1)),
            ("member", json!("Pin1")),
            ("custom", json!(true)),
            ("custom_input", json!(["25 mm", "4 mm"])),
        ] {
            let mut wrong = record.clone();
            wrong["output"][field] = foreign;
            fs::write(&receipt, serde_json::to_vec(&wrong).unwrap()).unwrap();
            let invalid = plan();
            assert_eq!(invalid["members"][2]["state"], "blocked", "{field}");
            assert_eq!(invalid["can_execute"], false, "{field}");
            assert_ne!(invalid["fingerprint"], resume["fingerprint"]);
        }
        fs::write(&receipt, &encoded).unwrap();
        assert_eq!(plan(), resume);
        fs::write(&output, b"changed").unwrap();
        let stale = plan();
        assert_eq!(stale["members"][2]["state"], "blocked");
        assert_eq!(stale["can_execute"], false);
        assert_ne!(stale["fingerprint"], resume["fingerprint"]);
        assert_eq!(fs::read(&output).unwrap(), b"changed");
        assert_eq!(fs::read(&receipt).unwrap(), encoded);
        assert!(!dir.join("Rotor-cache/Rotor1.ipt").exists());
    }
}

#[test]
fn ipart_routes_schema_keeps_inspection_trial_and_export_distinct() {
    let mut c = Client::new();
    let list = c.request("tools/list", json!({}));
    let tools = list["result"]["tools"].as_array().unwrap();
    for action in ["audit", "plan", "trial", "export"] {
        let name = format!("inventor_ipart_routes_{action}");
        let tool = tools
            .iter()
            .find(|t| t["name"] == name)
            .unwrap_or_else(|| panic!("Missing {name}"));
        assert_eq!(
            tool["annotations"]["readOnlyHint"] == true,
            action != "export",
            "{name}"
        );
        assert_eq!(
            tool["annotations"]["destructiveHint"] == true,
            action == "export",
            "{name}"
        );
        let schema = &tool["inputSchema"];
        assert_eq!(schema["type"], "object");
        assert_eq!(schema["additionalProperties"], false);
        let fields = schema["properties"].as_object().unwrap();
        let required = schema["required"].as_array().unwrap();
        let mut expected = vec![("document_id", "string")];
        if action != "audit" {
            expected.push(("changes", "array"));
        }
        if matches!(action, "trial" | "export") {
            expected.push(("fingerprint", "string"));
        }
        assert_eq!(fields.len(), expected.len(), "{name}");
        assert_eq!(required.len(), expected.len(), "{name}");
        for (field, ty) in expected {
            assert!(required.contains(&json!(field)), "{name} {field}");
            assert_eq!(fields[field]["type"], ty, "{name} {field}");
        }
        if action == "audit" {
            continue;
        }
        assert_eq!(fields["changes"]["items"]["$ref"], "#/$defs/IPartRoute");
        let change = &schema["$defs"]["IPartRoute"];
        assert_eq!(change["type"], "object");
        assert_eq!(change["additionalProperties"], false);
        let required = change["required"].as_array().unwrap();
        assert_eq!(required.len(), 2);
        assert!(required.contains(&json!("path")) && required.contains(&json!("row")));
        let props = change["properties"].as_object().unwrap();
        assert_eq!(props.len(), 6);
        assert_eq!(props["path"]["type"], "array");
        assert_eq!(props["path"]["items"]["type"], "string");
        assert_eq!(props["row"]["type"], "integer");
        assert_eq!(props["all_instances"]["type"], "boolean");
        assert_eq!(props["all_instances"]["default"], false);
        for field in ["member_file", "factory_file", "expected_part_number"] {
            let types = props[field]["type"].as_array().unwrap();
            assert_eq!(types.len(), 2);
            assert!(
                types.contains(&json!("string")) && types.contains(&json!("null")),
                "{name} {field}"
            );
        }
    }
}

#[test]
fn ipart_routes_reject_malformed_requests_before_connecting() {
    let mut c = Client::new();
    // Exercise deserialization only. Never submit a well-formed route to a live handler.
    for action in ["audit", "plan", "trial", "export"] {
        let name = format!("ipart_routes_{action}");
        let mut reject = |args: Value| {
            let reply = c.call(&name, args);
            assert_eq!(reply["result"]["isError"], true, "{name} {reply}");
            let text = reply["result"]["content"][0]["text"].as_str().unwrap();
            assert!(text.contains("deserialize parameters"), "{name} {reply}");
        };
        let route = json!({"path":["Branch:1","Plate:2"],"row":2});
        let mut base = json!({"document_id":"offline"});
        if action != "audit" {
            base["changes"] = json!([route]);
        }
        if matches!(action, "trial" | "export") {
            base["fingerprint"] = json!("a".repeat(64));
        }
        for key in base.as_object().unwrap().keys() {
            let mut missing = base.clone();
            missing.as_object_mut().unwrap().remove(key);
            reject(missing);
            let mut wrong = base.clone();
            wrong[key] = Value::Null;
            reject(wrong);
        }
        let mut extra = base.clone();
        extra["commit"] = json!(true);
        reject(extra);
        if action == "audit" {
            base["changes"] = json!([route]);
            reject(base);
            continue;
        }
        if action == "plan" {
            let mut signed = base.clone();
            signed["fingerprint"] = json!("b".repeat(64));
            reject(signed);
        }
        for key in ["path", "row"] {
            let mut missing = base.clone();
            missing["changes"][0].as_object_mut().unwrap().remove(key);
            reject(missing);
        }
        for (field, value) in [
            ("path", json!("Branch:1/Plate:2")),
            ("path", json!(["Branch:1", 2])),
            ("row", json!(1.5)),
            ("member_file", json!({"path":"Plate.ipt"})),
            ("factory_file", json!(false)),
            ("all_instances", json!("true")),
            ("expected_part_number", json!(17)),
            ("replace_all", json!(true)),
        ] {
            let mut bad = base.clone();
            bad["changes"][0][field] = value;
            reject(bad);
        }
    }
}

#[test]
fn ipart_switch_row_comparison() {
    let mut c = Client::new();
    let mut a = json!({"factory_file":"C:/Model/Plate.ipt","sha256":"1".repeat(64),"index":1,"member":"P20",
        "part_name":"P20.ipt","custom_factory":false,"cache_dir":"C:/Model/Plate",
        "cells":[{"heading":"Width","value":"20 mm","valid":true,"custom":false},{"heading":"Height","value":"5 mm","valid":true,"custom":false}]});
    let mut b = a.clone();
    b["index"] = json!(2);
    b["member"] = json!("P35");
    b["part_name"] = json!("P35");
    b["cells"][0]["value"] = json!("35 mm");
    let req = json!({"current":a,"target":b});
    let select = "ipart_compare_rows";
    let r = c.ok(select, req.clone());
    assert_eq!(r["changes"].as_array().unwrap().len(), 1);
    assert_eq!(r["changes"][0]["to"], "35 mm");
    assert_eq!(
        std::path::Path::new(r["to_cache"].as_str().unwrap()),
        std::path::Path::new("C:/Model/Plate/P35.ipt")
    );
    for (ptr, new) in [
        ("/sha256", json!("9".repeat(64))),
        ("/factory_file", json!("D:/Plate.ipt")),
        ("/cells/0/heading", json!("Different")),
        ("/index", json!(1)),
        ("/part_name", json!("p20.ipt")),
        ("/cells/0/valid", json!(false)),
        ("/custom_factory", json!(true)),
        ("/cache_dir", json!("D:/Cache")),
    ] {
        let mut bad = req.clone();
        *bad["target"].pointer_mut(ptr).unwrap() = new;
        assert_eq!(c.call(select, bad)["result"]["isError"], true, "{ptr}");
    }
    for s in [&mut a, &mut b] {
        s["custom_factory"] = json!(true);
        s["cache_dir"] = Value::Null;
        s["cells"][0]["custom"] = json!(true);
        s["cells"][1]["custom"] = json!(true);
        s["cells"][1]["increment"] = json!("1 mm");
    }
    let req = json!({"current":a,"target":b,"overrides":[{"column":2,"value":"12 mm"}]});
    let value = c.ok(select, req.clone());
    assert_eq!(value["ordered_custom_values"], json!(["35 mm", "12 mm"]));
    assert_eq!(value["custom_inputs"][0]["overridden"], false);
    assert_eq!(value["custom_inputs"][1]["increment"], "1 mm");
    assert_eq!(value["changes"][1]["to"], "12 mm");
    assert_eq!(value["changes"][1]["target_default"], "5 mm");
    let mut invalid = req;
    invalid["overrides"][0]["value"] = json!("=A1");
    assert_eq!(c.call(select, invalid)["result"]["isError"], true);
}

#[test]
fn nested_profile_area_and_volume() {
    let mut c = Client::new();
    let loops = json!([
        [[2, 2], [8, 2], [8, 8], [2, 8]],
        [[3, 3], [3, 7], [7, 7], [7, 3]],
        [[0, 0], [0, 10], [10, 10], [10, 0]],
        [[4, 4], [6, 4], [6, 6], [4, 6]]
    ]);
    let r = c.ok("region_plan", json!({"loops_mm":loops,"depth_mm":-2}));
    assert_eq!(r["area_mm2"], 76.);
    assert_eq!(r["centroid_mm"], json!([5., 5.]));
    assert_eq!(r["perimeter_mm"], 88.);
    assert_eq!(r["swept_volume_mm3"], 152.);
    assert_eq!(
        r["regions"],
        json!([
            {"profile":1,"outer_loop":2,"inner_loops":[4],"area_mm2":12.},
            {"profile":2,"outer_loop":3,"inner_loops":[1],"area_mm2":64.}
        ])
    );
    let v = c.ok("region_plan", json!({"loops_mm":loops,"angle_deg":90}));
    assert!((v["swept_volume_mm3"].as_f64().unwrap() - 190. * std::f64::consts::PI).abs() < 1e-9);
    assert_eq!(
        c.call(
            "region_plan",
            json!({"loops_mm":loops,"angle_deg":90,"depth_mm":1})
        )["result"]["isError"],
        true
    );
    let negative = json!([[[0, -2], [2, -1], [1, 1]]]);
    assert_eq!(
        c.call("region_plan", json!({"loops_mm":negative,"angle_deg":360}))["result"]["isError"],
        true
    );
}
#[test]
fn invalid_loop_topology() {
    let mut c = Client::new();
    let outer = json!([[0, 0], [10, 0], [10, 10], [0, 10]]);
    for bad in [
        outer.clone(),
        json!([[0, 1], [1, 2], [3, 4]]),
        json!([[0, 0], [2, 1], [1, 2]]),
        json!([[9, 9], [11, 7], [11, 12]]),
        json!([[1, 1], [8, 8], [1, 8], [8, 1]]),
        json!([[1, 1], [3, 1], [2, 1], [1, 3]]),
        json!([[1, 1], [5, 1], [1, 4], [1, 1]]),
        json!([[1, 1], [2, 2]]),
    ] {
        assert_eq!(
            c.call("region_plan", json!({"loops_mm":[outer,bad]}))["result"]["isError"],
            true,
            "{bad}"
        );
    }
    let r = c.ok(
        "region_plan",
        json!({"loops_mm":[[[0,0],[4,0],[4,1],[1,1],[1,4],[0,4]],[[2,2],[3,2],[3,3],[2,3]]]}),
    );
    assert_eq!(r["area_mm2"], 8.);
    assert_eq!(r["regions"].as_array().unwrap().len(), 2);
}

#[test]
fn assembly_path_layout() {
    let mut c = Client::new();
    let mut cut = json!({"name":"Groove","participants":["Panel:1"],"origin_mm":[10,20,30],"direction":[1,0,0],"x_direction":[0,1,0],
        "profile":{"kind":"revolve","loops_mm":[[[0,1],[4,1],[4,3],[0,3]]],"angle_deg":-180},
        "pattern":{"name":"Array","layout":{"kind":"rectangular","columns":3,"rows":1,"column_spacing_mm":12.},"suppress":[2]}});
    let p = c.ok("assembly_cut_layout", json!({"cut":cut}));
    assert_eq!(p["travel"]["axis_direction"], json!([0., 1., 0.]));
    assert!(
        (p["travel"]["active_volume_mm3"].as_f64().unwrap() - 32. * std::f64::consts::PI).abs()
            < 1e-8
    );
    assert_eq!(p["layout"]["elements"][1]["profiles"], json!([]));
    for bad in [json!(0), json!(-361)] {
        cut["profile"]["angle_deg"] = bad;
        assert_eq!(
            c.call("assembly_cut_layout", json!({"cut":cut}))["result"]["isError"],
            true
        );
    }
    cut["profile"] = json!({"kind":"sweep","loops_mm":[[[0,1],[4,1],[4,3],[0,3]]],"segments":[{"kind":"line","length_mm":8},{"kind":"arc","angle_deg":90,"radius_mm":5}]});
    let p = c.ok("assembly_cut_layout", json!({"cut":cut}));
    for (i, target) in [23., 20., 35.].iter().enumerate() {
        assert!(
            (p["travel"]["segments"][1]["end_world_mm"][i]
                .as_f64()
                .unwrap()
                - target)
                .abs()
                < 1e-8
        );
    }
    cut["depth_mm"] = json!(2.);
    assert_eq!(
        c.call("assembly_cut_layout", json!({"cut":cut}))["result"]["isError"],
        true
    );
}

#[test]
fn assembly_sketch_patterns() {
    let mut c = Client::new();
    let mut cut = json!({"name":"Hole","participants":["Panel:1"],"origin_mm":[10.,20.,30.],"direction":[1,0,0],"x_direction":[0,1,0],
        "profile":{"kind":"drill","diameter_mm":1.,"centers_mm":[[3.,4.]]},
        "pattern":{"name":"Array","layout":{"kind":"sketch","points_mm":[[2,4],[5,8],[8,12],[16,12]]},"suppress":[2]}});
    let p = c.ok("assembly_cut_layout", json!({"cut":cut}));
    let list = &p["layout"]["elements"];
    assert_eq!(list[0]["translation_mm"], json!([0., 0.]));
    assert_eq!(list[0]["locator_world_mm"], json!([10., 22., 34.]));
    assert_eq!(list[1]["profiles"], json!([]));
    assert_eq!(list[2]["profiles"], json!([2]));
    assert_eq!(list[3]["centers_world_mm"], json!([[10., 37., 42.]]));
    cut["pattern"]["layout"] =
        json!({"kind":"along_polyline","points_mm":[[2,4],[8,12],[16,12]],"stations_mm":[5,10,18]});
    assert_eq!(
        p["layout"],
        c.ok("assembly_cut_layout", json!({"cut":cut}))["layout"]
    );
    for bad in [
        json!({"kind":"sketch","points_mm":[[1,2],[1,2],[5,6]]}),
        json!({"kind":"sketch","points_mm":[[0,0],[1,0],[0,0.00001]]}),
        json!({"kind":"along_polyline","points_mm":[[0,0],[5,0]],"stations_mm":[4,6]}),
        json!({"kind":"along_polyline","points_mm":[[0,0],[5,0]],"stations_mm":[4,3]}),
        json!({"kind":"along_polyline","points_mm":[[0,0],[5,0],[0,0]],"stations_mm":[3,7]}),
    ] {
        cut["pattern"]["layout"] = bad;
        assert_eq!(
            c.call("assembly_cut_layout", json!({"cut":cut}))["result"]["isError"],
            true
        );
    }
}

#[test]
#[ignore = "Optional nested IAM and thread.xls"]
fn standalone_assembly_threads() {
    let Ok(root) = std::env::var("INVENTOR_TEST_NESTED") else {
        return;
    };
    let mut c = Client::new();
    let source = json!({"path":std::path::Path::new(&root).join("main_frame_assem.iam")});
    for (leaf, face, internal, class) in [
        ("DIN 7985 (Z) M3.5x14-Z:1", 23_usize, false, "6g"),
        (
            "DIN 934 - replaced by DIN EN 24032/28673/28674 M3.5:1",
            2,
            true,
            "6H",
        ),
    ] {
        let path = json!(["Bolted Connection:1", leaf]);
        let faces = c.ok(
            "assembly_cut_faces",
            json!({"source":source,"occurrence":path,"body":1}),
        );
        let band = &faces["items"][face - 1]["thread_band"];
        let mut thread = json!({"name":"Test","occurrence":path,"face":face,"body":1,"start_edge":2,
            "standard":"ISO Metric profile","designation":"M3.5x0.6","class":class,"internal":internal,
            "left_handed":true,"geometry_version":faces["geometry_version"]});
        let plan = c.ok(
            "assembly_thread_plan",
            json!({"source":source,"thread":thread}),
        );
        assert_eq!(plan["can_apply"], false);
        assert!(plan.get("fingerprint").is_none());
        assert_eq!(plan["run"]["model_diameter_matches"], true);
        assert_eq!(plan["run"]["table"]["pitch_mm"], 0.6);
        assert_eq!(plan["run"]["start_mm"], band["ends_mm"][1]);
        assert_eq!(plan["run"]["depth_mm"], band["length_mm"]);
        assert_eq!(plan["run"]["right_handed"], false);
        thread["offset_mm"] = json!(0.25);
        thread["depth_mm"] = json!(1.2);
        let part = c.ok(
            "assembly_thread_plan",
            json!({"source":source,"thread":thread}),
        );
        assert_eq!(part["run"]["pitches"], 2.);
        for (key, v) in [
            ("depth_mm", json!(400)),
            ("start_edge", json!(0)),
            ("class", json!("ZZZ")),
            ("internal", json!(!internal)),
            ("geometry_version", json!("stale")),
        ] {
            let mut bad = thread.clone();
            bad[key] = v;
            assert_eq!(
                c.call(
                    "assembly_thread_plan",
                    json!({"source":source,"thread":bad})
                )["result"]["isError"],
                true
            );
        }
    }
}

#[test]
fn assembly_pattern_coordinates() {
    let mut c = Client::new();
    let mut cut = json!({"name":"Seed","participants":["Panel:1"],"origin_mm":[10.,20.,30.],"direction":[1,0,0],"x_direction":[0,1,0],
        "profile":{"kind":"drill","diameter_mm":1.,"centers_mm":[[2.,0.],[4.,0.]]},
        "pattern":{"name":"Grid","layout":{"kind":"rectangular","columns":3,"rows":2,"column_spacing_mm":8.,"row_spacing_mm":7.,"angle_deg":90.},"suppress":[2,5]}});
    let plan = c.ok("assembly_cut_layout", json!({"cut":cut}));
    assert_eq!(plan["layout"]["active_count"], 4);
    let elems = &plan["layout"]["elements"];
    assert_eq!(elems[1]["profiles"], json!([]));
    assert_eq!(elems[3]["profiles"], json!([5, 6]));
    let near = |p: &Value, expected: [f64; 3]| {
        for (i, v) in expected.iter().enumerate() {
            assert!((p[i].as_f64().unwrap() - v).abs() < 1e-8, "{p}");
        }
    };
    near(&elems[5]["centers_world_mm"][1], [10., 17., 46.]);
    cut["pattern"] = json!({"name":"Array","layout":{"kind":"circular","center_mm":[0,0],"count":4,"step_deg":-90.}});
    let plan = c.ok("assembly_cut_layout", json!({"cut":cut}));
    near(
        &plan["layout"]["elements"][1]["centers_world_mm"][0],
        [10., 20., 28.],
    );
    near(
        &plan["layout"]["elements"][3]["centers_world_mm"][1],
        [10., 20., 34.],
    );
    cut["pattern"] =
        json!({"name":"Reverse","layout":{"kind":"mirror","point_mm":[0,0],"axis_angle_deg":45.}});
    let plan = c.ok("assembly_cut_layout", json!({"cut":cut}));
    near(
        &plan["layout"]["elements"][1]["centers_world_mm"][1],
        [10., 20., 34.],
    );
}
#[test]
fn assembly_pattern_invalid_requests() {
    let mut c = Client::new();
    let base = json!({"name":"Seed","participants":["Panel:1"],"origin_mm":[0.,0.,0.],"direction":[0,0,1],"x_direction":[1,0,0],
        "profile":{"kind":"drill","diameter_mm":2.,"centers_mm":[[4.,0.]],"recess":{"kind":"counterbore","diameter_mm":3.,"depth_mm":0.5}},
        "pattern":{"name":"Grid","layout":{"kind":"rectangular","columns":3,"column_spacing_mm":8.}}});
    for (path, value) in [
        ("name", json!("seed")),
        ("suppress", json!([2, 2])),
        ("suppress", json!([0])),
        ("suppress", json!([1])),
        ("suppress", json!([2, 3])),
        ("suppress", json!([4])),
        (
            "layout",
            json!({"kind":"rectangular","columns":0,"column_spacing_mm":6}),
        ),
        (
            "layout",
            json!({"kind":"rectangular","columns":2,"column_spacing_mm":3}),
        ),
        (
            "layout",
            json!({"kind":"rectangular","columns":8,"rows":9,"column_spacing_mm":8.,"row_spacing_mm":8.}),
        ),
        (
            "layout",
            json!({"kind":"rectangular","columns":2,"rows":2,"column_spacing_mm":8.}),
        ),
        (
            "layout",
            json!({"kind":"circular","center_mm":[0,0],"count":5,"step_deg":90}),
        ),
        (
            "layout",
            json!({"kind":"circular","center_mm":[4,0],"count":4,"step_deg":90}),
        ),
        (
            "layout",
            json!({"kind":"mirror","point_mm":[4,0],"axis_angle_deg":90}),
        ),
    ] {
        let mut bad = base.clone();
        bad["pattern"][path] = value;
        assert_eq!(
            c.call("assembly_cut_layout", json!({"cut":bad}))["result"]["isError"],
            true,
            "{bad}"
        );
    }
    let mut bad = base.clone();
    bad["profile"] = json!({"kind":"polygon","vertices_mm":[[0.,0.],[10.,0.],[10.,5.],[0.,5.]]});
    assert_eq!(
        c.call("assembly_cut_layout", json!({"cut":bad}))["result"]["isError"],
        true
    );
}

#[test]
#[ignore = "Requires Inventor 2023 Design Data XLS files"]
fn assembly_fasteners() {
    let mut c = Client::new();
    let tap = json!({"standard":"ISO Metric profile","designation":"M6x1","class":"6H","left_handed":true,"thread_depth_mm":6.5});
    let mut cut = json!({"name":"H","origin_mm":[0,0,0],"direction":[0,0,1],"x_direction":[1,0,0],"participants":["Part:1"],"depth_mm":10.,
 "profile":{"kind":"drill","centers_mm":[[0,0]],"tap":tap,"recess":{"kind":"counterbore","diameter_mm":9.,"depth_mm":3.},"tip_deg":118.}});
    let run =
        |c: &mut Client, p: &Value| c.ok("assembly_cut_layout", json!({"cut":p}))["bore"].clone();
    let default = run(&mut c, &cut);
    assert_eq!(default["diameter_source"], "offline_default");
    assert_eq!(default["thread"]["pitch_mm"], 1.);
    assert_eq!(default["diameter_mm"], 5.);
    assert_eq!(default["spacing_diameter_mm"], 6.294);
    for (mode, d) in [
        ("tap_drill", 5.),
        ("minor", 4.917),
        ("major", 6.),
        ("pitch", 5.35),
    ] {
        cut["profile"]["tap"]["model_diameter"] = json!(mode);
        let result = run(&mut c, &cut);
        assert_eq!(result["diameter_mm"], d);
        assert_eq!(result["diameter_source"], "offline_input");
    }
    cut["profile"] = json!({"kind":"drill","centers_mm":[[0,0]],"tap":{"standard":"ANSI Unified Screw Threads","designation":"1/4-20 UNC","class":"2B"}});
    let ansi = run(&mut c, &cut);
    assert_eq!(ansi["thread"]["metric"], false);
    assert!((ansi["thread"]["pitch_mm"].as_f64().unwrap() - 1.27).abs() < 1e-9);
    assert!((ansi["diameter_mm"].as_f64().unwrap() - 5.1054).abs() < 1e-9);
    let clearance = json!({"standard":"ISO","fastener":"Countersunk Flat Head Screw ISO 2009/7046","size":"M6","fit":"normal"});
    cut["profile"] = json!({"kind":"drill","centers_mm":[[0,0]],"clearance":clearance});
    for (fit, d) in [("close", 6.4), ("normal", 6.6), ("loose", 7.)] {
        cut["profile"]["clearance"]["fit"] = json!(fit);
        assert_eq!(run(&mut c, &cut)["diameter_mm"], d);
    }
    for extra in [
        json!({}),
        json!({"tap":tap,"diameter_mm":5.}),
        json!({"tap":tap,"clearance":clearance}),
        json!({"tap":{"standard":"ISO Metric profile","designation":"M6x1","class":"6g"}}),
        json!({"tap":{"standard":"NPT","designation":"1/4","class":"2B"}}),
        json!({"tap":{"standard":"ISO Metric profile","designation":"M6x1","class":"6H","thread_depth_mm":10.}}),
        json!({"tap":tap,"recess":{"kind":"counterbore","diameter_mm":9.,"depth_mm":4.}}),
        json!({"tap":tap,"centers_mm":[[0,0],[6.1,0]]}),
        json!({"clearance":clearance,"centers_mm":[[0,0],[6.6,0]]}),
    ] {
        cut["profile"] = json!({"kind":"drill","centers_mm":[[0,0]]});
        cut["profile"]
            .as_object_mut()
            .unwrap()
            .extend(extra.as_object().unwrap().clone());
        assert_eq!(
            c.call("assembly_cut_layout", json!({"cut":cut}))["result"]["isError"],
            true,
            "{cut}"
        );
    }
}

#[test]
fn assembly_participant_paths() {
    let mut c = Client::new();
    let mut cut = json!({"name":"Bore","participants":["Top:1",["Left:1","Side:1","Plate:1"],["Right:1","Side:1","Plate:1"],["Root:1"]],
        "origin_mm":[0,0,0],"direction":[0,0,1],"x_direction":[1,0,0],"profile":{"kind":"drill","centers_mm":[[10,10]],"diameter_mm":2}});
    let review = c.ok("assembly_cut_layout", json!({"cut":cut}));
    assert_eq!(
        review["cut"]["participants"],
        json!([
            "Top:1",
            ["Left:1", "Side:1", "Plate:1"],
            ["Right:1", "Side:1", "Plate:1"],
            "Root:1"
        ])
    );
    for invalid in [
        json!([[]]),
        json!([["NoParent", ""]]),
        json!(["Top:1", ["Top:1"]]),
        json!([["R", "P"], ["R", "P"]]),
        json!([vec!["deep"; 33]]),
    ] {
        cut["participants"] = invalid;
        assert_eq!(
            c.call("assembly_cut_layout", json!({"cut":cut}))["result"]["isError"],
            true
        );
    }
}

// Same source part and same leaf name in two transformed subassemblies.
// Exercise the native participant readback before and after pattern creation.
fn nested_design(c: &mut Client, component: &Value) {
    let child = c.ok("new_assembly", json!({}));
    c.ok("place",json!({"document_id":child["document_id"],"path":component,"x_mm":4,"y_mm":6,"z_mm":0,"grounded":true}));
    let saved = c.ok(
        "export",
        json!({"document_id":child["document_id"],"name":"NestedCell","format":"iam"}),
    );
    let files = [component.as_str().unwrap(), saved["path"].as_str().unwrap()];
    let originals = files.map(|p| std::fs::read(p).unwrap());
    let parent = c.ok("new_assembly", json!({}));
    let aid = &parent["document_id"];
    for z in [0, 30] {
        c.ok("place",json!({"document_id":aid,"path":files[1],"x_mm":120,"y_mm":10,"z_mm":z,"rotation_z_deg":90,"grounded":true}));
    }
    let source = json!({"document_id":aid});
    let tree = c.ok("assembly_tree", json!({"source":source}));
    let mut leaves = tree["items"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|r| r["type"] == "part")
        .collect::<Vec<_>>();
    leaves.sort_by(|a, b| {
        a["translation_mm"][2]
            .as_f64()
            .unwrap()
            .total_cmp(&b["translation_mm"][2].as_f64().unwrap())
    });
    assert_eq!(leaves.len(), 2);
    let first = &leaves[0]["path"];
    let second = &leaves[1]["path"];
    assert_ne!(first[0], second[0]);
    assert_eq!(first[1], second[1]);
    let mut cut = json!({"name":"NestedSeed","participants":[first],"origin_mm":[0,0,-1],"direction":[0,0,1],"x_direction":[1,0,0],
        "profile":{"kind":"drill","centers_mm":[[74.,79.]],"diameter_mm":4.},
        "pattern":{"name":"NestedPair","layout":{"kind":"rectangular","columns":2,"column_spacing_mm":12.}}});
    let plan = c.ok("assembly_cut_plan", json!({"source":source,"cut":cut}));
    assert_eq!(plan["can_apply"], true, "{plan}");
    assert_eq!(plan["excluded_intersections"], json!([second]));
    assert_eq!(plan["pattern"]["copy_participants"], json!([first]));
    let mut swapped = cut.clone();
    swapped["participants"] = json!([second]);
    assert_eq!(
        c.call(
            "assembly_cut",
            json!({"document_id":aid,"cut":swapped,"fingerprint":plan["fingerprint"]})
        )["result"]["isError"],
        true
    );
    let plan = c.ok("assembly_cut_plan", json!({"source":source,"cut":cut}));
    let done = c.ok(
        "assembly_cut",
        json!({"document_id":aid,"cut":cut,"fingerprint":plan["fingerprint"]}),
    );
    assert_eq!(done["result"]["participants"][0]["path"], *first);
    assert!(
        (done["result"]["removed_mm3"].as_f64().unwrap() - 80. * std::f64::consts::PI).abs() < 0.2
    );
    let faces = c.ok(
        "assembly_cut_faces",
        json!({"source":source,"occurrence":second,"body":1}),
    );
    let plane = faces["items"]
        .as_array()
        .unwrap()
        .iter()
        .find(|f| {
            f["eligible"] == true
                && f["normal"][2].as_f64().unwrap().abs() > 0.99999
                && (f["plane_point_mm"][2].as_f64().unwrap() - 30.).abs() < 1e-6
        })
        .unwrap();
    cut["name"] = json!("NestedStop");
    cut["pattern"] = Value::Null;
    cut["profile"] = json!({"kind":"polygon","vertices_mm":[[78,50],[82,50],[82,54],[78,54]]});
    cut["to_face"] = json!({"occurrence":second,"body":1,"face":plane["index"],"geometry_version":faces["geometry_version"]});
    let plan = c.ok("assembly_cut_plan", json!({"source":source,"cut":cut}));
    assert_eq!(plan["termination"]["occurrence"], *second);
    assert_eq!(plan["can_apply"], true, "{plan}");
    let done = c.ok(
        "assembly_cut",
        json!({"document_id":aid,"cut":cut,"fingerprint":plan["fingerprint"]}),
    );
    assert!((done["result"]["removed_mm3"].as_f64().unwrap() - 160.).abs() < 0.2);
    let planes = c.ok(
        "assembly_cut_planes",
        json!({"source":source,"occurrence":second}),
    );
    let xy = &planes["items"][2];
    assert_eq!(xy["eligible"], true, "{planes}");
    assert_eq!(xy["to_plane"]["plane"], "xy");
    assert!((xy["plane_point_mm"][2].as_f64().unwrap() - 30.).abs() < 1e-6);
    cut["to_face"] = Value::Null;
    cut["to_plane"] = xy["to_plane"].clone();
    cut["name"] = json!("NestedPlaneHole");
    cut["profile"] = json!({"kind":"drill","centers_mm":[[55,65]],"diameter_mm":3});
    let apply = |c: &mut Client, cut: &Value, expected: f64| {
        let plan = c.ok("assembly_cut_plan", json!({"source":source,"cut":cut}));
        assert_eq!(plan["can_apply"], true, "{plan}");
        let done = c.ok(
            "assembly_cut",
            json!({"document_id":aid,"cut":cut,"fingerprint":plan["fingerprint"]}),
        );
        assert!(
            (done["result"]["removed_mm3"].as_f64().unwrap() - expected).abs() < 0.2,
            "{done}"
        );
    };
    apply(c, &cut, 22.5 * std::f64::consts::PI);
    cut["name"] = json!("FixedIncline");
    cut["to_plane"] = json!({"kind":"fixed","point_mm":[55.,100.,6.],"normal":[-0.25,0.,1.]});
    cut["profile"] = json!({"kind":"polygon","vertices_mm":[[53,98],[57,98],[57,102],[53,102]]});
    apply(c, &cut, 96.);
    let planes = c.ok("assembly_cut_planes", json!({"source":source}));
    let slope = planes["items"]
        .as_array()
        .unwrap()
        .iter()
        .find(|v| {
            v["eligible"] == true
                && v["to_plane"]["kind"] == "named"
                && v["normal"][0].as_f64().unwrap().abs() > 0.23
                && v["normal"][2].as_f64().unwrap().abs() > 0.96
        })
        .unwrap();
    cut["name"] = json!("ReuseIncline");
    cut["to_plane"] = slope["to_plane"].clone();
    cut["profile"] =
        json!({"kind":"polygon","vertices_mm":[[53.5,110],[56.5,110],[56.5,113],[53.5,113]]});
    apply(c, &cut, 54.);
    assert_eq!(
        c.call("assembly_cut_plan", json!({"source":source,"cut":cut}))["result"]["isError"],
        true
    );
    c.ok(
        "export",
        json!({"document_id":aid,"name":"NestedResult","format":"iam"}),
    );
    assert_eq!(files.map(|p| std::fs::read(p).unwrap()), originals);
}

#[test]
fn assembly_work_planes() {
    let mut c = Client::new();
    let mut cut = json!({"name":"PlaneCut","participants":["Part:1"],"origin_mm":[0,0,-2],"direction":[0,0,1],"x_direction":[1,0,0],
        "profile":{"kind":"polygon","vertices_mm":[[0,0],[4,0],[4,3],[0,3]]},
        "to_plane":{"kind":"origin","plane":"xy"}});
    let result = c.ok("assembly_cut_layout", json!({"cut":cut}));
    assert_eq!(result["termination"]["source"], "computed_origin");
    assert_eq!(
        result["termination"]["profiles"][0]["depth_range_mm"],
        json!([2., 2.])
    );
    cut["to_plane"] = json!({"kind":"fixed","point_mm":[0,0,1],"normal":[-0.5,0,1]});
    cut["pattern"] =
        json!({"name":"Pair","layout":{"kind":"rectangular","columns":2,"column_spacing_mm":8}});
    let r = c.ok("assembly_cut_layout", json!({"cut":cut}));
    let profiles = &r["termination"]["profiles"];
    assert_eq!(profiles[0]["depth_range_mm"], json!([3., 5.]));
    assert_eq!(profiles[1]["depth_range_mm"], json!([7., 9.]));
    assert_eq!(r["termination"]["unbounded"], true);
    assert_eq!(profiles[0]["uncovered_mm2"], 0.);
    let mut bad = cut.clone();
    bad["depth_mm"] = json!(7.);
    assert_eq!(
        c.call("assembly_cut_layout", json!({"cut":bad}))["result"]["isError"],
        true
    );
    for plane in [
        json!({"kind":"origin","plane":"xz"}),
        json!({"kind":"origin","plane":"xy","occurrence":["A:1","B:1"]}),
        json!({"kind":"fixed","point_mm":[0,0,-3],"normal":[0,0,1]}),
        json!({"kind":"fixed","point_mm":[0,0,0],"normal":[0,0,0]}),
        json!({"kind":"fixed","point_mm":[0,0,0],"normal":[0.25,0,1]}),
        json!({"kind":"named","name":"X","geometry_version":"xyz"}),
    ] {
        cut["to_plane"] = plane;
        assert_eq!(
            c.call("assembly_cut_layout", json!({"cut":cut}))["result"]["isError"],
            true,
            "{cut}"
        );
    }
}

#[test]
#[ignore = "Requires Inventor thread.xls"]
fn oblique_partial_tap() {
    let mut c = Client::new();
    let mut cut = json!({"name":"Slope","participants":["P:1"],"origin_mm":[0,0,0],"direction":[0,0,1],"x_direction":[1,0,0],
    "to_plane":{"kind":"fixed","point_mm":[0.,0.,15.],"normal":[0.3,0.4,1.]},
    "profile":{"kind":"drill","centers_mm":[[0.,0.]],"tap":{"standard":"ISO Metric profile","designation":"M6x1","class":"6H","thread_depth_mm":10.4}},
    "pattern":{"name":"Pair","layout":{"kind":"rectangular","columns":2,"column_spacing_mm":10}}});
    // Second center depth 12 mm, shortest point 12 - 3.147 * 0.5 = 10.4265.
    let r = c.ok("assembly_cut_layout", json!({"cut":cut}));
    assert_eq!(r["termination"]["profiles"].as_array().unwrap().len(), 2);
    cut["profile"]["tap"]["thread_depth_mm"] = json!(10.43);
    assert_eq!(
        c.call("assembly_cut_layout", json!({"cut":cut}))["result"]["isError"],
        true
    );
    cut["pattern"] = Value::Null;
    c.ok("assembly_cut_layout", json!({"cut":cut}));
}

#[test]
fn planar_angles_and_symmetry() {
    let mut c = Client::new();
    let example: Value =
        serde_json::from_str(include_str!("../examples/angular_bracket.json")).unwrap();
    let bracket = &example["steps"][0]["input"]["network"];
    let p = c.ok("sketch_dof", bracket.clone());
    assert_eq!(p["rank"], 14, "{p}");
    assert_eq!(p["dependent_constraints"], json!([]));
    assert_eq!(p["dimensions"][1]["unit"], "deg");
    assert!(
        (p["dimensions"][1]["value"].as_f64().unwrap() - 1.25_f64.atan().to_degrees()).abs() < 1e-9
    );
    assert_eq!(p["dimensions"][2]["value"], 12.);
    assert_eq!(p["dimensions"][4]["value"], 8.);
    let mut elbow = json!({"points_mm":[[0,0],[10,0],[13,4]],"lines":[[1,2],[2,3]],"dimension_strategy":"angular"});
    let p = c.ok("sketch_dof", elbow.clone());
    assert_eq!(p["remaining_after_suggestions"], 0);
    let rule = &p["suggested_dimensions"][0];
    assert_eq!(rule["rule"]["kind"], "angle");
    assert_eq!(rule["rule"]["reverse"], json!([true, false]));
    assert!((rule["value"].as_f64().unwrap() - (-0.6_f64).acos().to_degrees()).abs() < 1e-9);
    elbow["constraints"] = p["suggestions"].clone();
    let solved = c.ok("sketch_dof", elbow.clone());
    assert_eq!(solved["degrees_of_freedom"], 0);
    elbow["constraints"] =
        json!([{"kind":"three_point_angle","points":[1,2,3]},{"kind":"angle","lines":[1,2]}]);
    let both = c.ok("sketch_dof", elbow.clone());
    assert_eq!(both["dependent_constraints"], json!([2]));
    assert!(
        (both["dimensions"][0]["value"].as_f64().unwrap()
            + both["dimensions"][1]["value"].as_f64().unwrap()
            - 180.)
            .abs()
            < 1e-9
    );
    for (network, rank) in [
        (
            json!({"points_mm":[[0,0],[10,0],[1,4],[1,-4]],"lines":[[1,2]],"constraints":[{"kind":"symmetric_points","points":[3,4],"axis":1}]}),
            2,
        ),
        (
            json!({"points_mm":[[0,0],[10,0],[3,5],[4,8],[4,-8],[3,-5]],"lines":[[1,2],[3,4],[5,6]],"constraints":[{"kind":"symmetric_lines","lines":[2,3],"axis":1}]}),
            4,
        ),
        (
            json!({"points_mm":[[0,0],[10,0],[3,5],[3,-5]],"lines":[[1,2],[1,3],[4,1]],"constraints":[{"kind":"symmetric_lines","lines":[2,3],"axis":1}]}),
            2,
        ),
        (
            json!({"points_mm":[[0,0],[10,0],[3,0],[6,0]],"lines":[[1,2],[3,4]],"constraints":[{"kind":"collinear","lines":[1,2]}]}),
            2,
        ),
        (
            json!({"points_mm":[[0,0],[10,0],[12,0]],"lines":[[1,2],[2,3]],"constraints":[{"kind":"collinear","lines":[1,2]}]}),
            1,
        ),
        (
            json!({"points_mm":[[0,0],[10,0],[0,5]],"lines":[[1,2]],"constraints":[{"kind":"point_offset","line":1,"point":3}]}),
            1,
        ),
        (
            json!({"points_mm":[[0,0],[10,0],[0,10]],"arcs":[{"center":1,"start":2,"end":3}],"constraints":[{"kind":"arc_diameter","arc":1}]}),
            2,
        ),
    ] {
        let p = c.ok("sketch_dof", network);
        assert_eq!(p["rank"], rank, "{p}");
        assert_eq!(p["dependent_constraints"], json!([]));
        assert_eq!(p["remaining_after_suggestions"], 0);
    }
    let mut pair = json!({"points_mm":[[0,0],[10,0],[3,4],[1,4]],"lines":[[1,2],[3,4]],"constraints":[{"kind":"line_offset","lines":[1,2],"linear_diameter":true}]});
    let p = c.ok("sketch_dof", pair.clone());
    assert_eq!(p["rank"], 2);
    assert_eq!(p["dimensions"][0]["value"], 8.);
    pair["constraints"]
        .as_array_mut()
        .unwrap()
        .insert(0, json!({"kind":"parallel","lines":[1,2]}));
    let p = c.ok("sketch_dof", pair.clone());
    assert_eq!(p["dependent_constraints"], json!([]));
    assert_eq!(p["rank"], 2);
    for rule in [
        json!({"kind":"angle","lines":[1,2]}),
        json!({"kind":"three_point_angle","points":[1,2,1]}),
        json!({"kind":"point_offset","point":1,"line":1}),
        json!({"kind":"symmetric_points","points":[3,4],"axis":1}),
        json!({"kind":"symmetric_lines","lines":[1,2],"axis":1}),
        json!({"kind":"collinear","lines":[1,2]}),
        json!({"kind":"line_offset","lines":[1,1]}),
    ] {
        pair["constraints"] = json!([rule]);
        assert_eq!(
            c.call("sketch_dof", pair.clone())["result"]["isError"],
            true,
            "{pair}"
        );
    }
    for ids in [json!([0]), json!([2, 2]), json!([99])] {
        let mut invalid = bracket.clone();
        invalid["construction_lines"] = ids;
        assert_eq!(c.call("sketch_dof", invalid)["result"]["isError"], true);
    }
}

#[test]
fn planar_arc_sweeps_and_joints() {
    let mut c = Client::new();
    let slot: Value = serde_json::from_str(include_str!("../examples/tangent_slot.json")).unwrap();
    let mut net = slot["steps"][0]["input"]["network"].clone();
    let out = c.ok("sketch_dof", net.clone());
    assert_eq!(out["rank"], 12, "{out}");
    assert_eq!(out["dependent_constraints"], json!([]));
    for (i, p) in [4, 3, 5, 6].into_iter().enumerate() {
        assert_eq!(out["contacts"][i]["shared_point"], p);
    }
    assert!(
        (out["dimensions"][1]["value"].as_f64().unwrap() - 5. * std::f64::consts::PI).abs() < 1e-8
    );
    net["constraints"].as_array_mut().unwrap().remove(2);
    assert_eq!(c.ok("sketch_dof", net)["degrees_of_freedom"], 1);
    let mut quarter = json!({"points_mm":[[0,0],[5,0],[0,5],[3,4],[-3,-4],[5.*0.5_f64.sqrt(),5.*0.5_f64.sqrt()]],"arcs":[{"center":1,"start":2,"end":3}],"constraints":[{"kind":"on_arc","point":4,"arc":1},{"kind":"arc_midpoint","point":6,"arc":1}],"dimension_strategy":"angular"});
    let report = c.ok("sketch_dof", quarter.clone());
    assert_eq!(report["rank"], 4);
    assert_eq!(report["arc_geometry"][0]["sweep_deg"], 90.);
    assert!(
        report["suggestions"]
            .as_array()
            .unwrap()
            .contains(&json!({"kind":"arc_length","arc":1}))
    );
    for r in [
        json!({"kind":"on_arc","point":5,"arc":1}),
        json!({"kind":"arc_midpoint","point":4,"arc":1}),
        json!({"kind":"arc_length","arc":0}),
    ] {
        quarter["constraints"] = json!([r]);
        assert_eq!(
            c.call("sketch_dof", quarter.clone())["result"]["isError"],
            true
        );
    }
    quarter["arcs"][0]["counterclockwise"] = json!(false);
    quarter["constraints"] =
        json!([{"kind":"on_arc","point":5,"arc":1},{"kind":"arc_length","arc":1}]);
    let major = c.ok("sketch_dof", quarter);
    assert_eq!(major["arc_geometry"][0]["sweep_deg"], -270.);
    assert!(
        (major["dimensions"][0]["value"].as_f64().unwrap() - 7.5 * std::f64::consts::PI).abs()
            < 1e-8
    );
}

#[test]
fn planar_internal_external_tangency() {
    let mut c = Client::new();
    let a = json!({"kind":"arc","index":1});
    let b = json!({"kind":"arc","index":2});
    let u = json!({"kind":"circle","index":1});
    let v = json!({"kind":"circle","index":2});
    let mut net = json!({"points_mm":[[0,0],[5,0],[0,5],[10,0],[10,-5],[3,0]],"arcs":[{"center":1,"start":2,"end":3},{"center":4,"start":2,"end":5}],"circles":[{"center":6,"radius_mm":2},{"center":1,"radius_mm":5}]});
    for (pair, relation, shared) in [
        (json!([a, b]), "external", json!(2)),
        (json!([a, u]), "internal", Value::Null),
        (json!([b, v]), "external", Value::Null),
        (json!([v, u]), "internal", Value::Null),
        (json!([u, v]), "internal", Value::Null),
    ] {
        net["constraints"] = json!([{"kind":"tangent_curves","curves":pair}]);
        let out = c.ok("sketch_dof", net.clone());
        assert_eq!(out["rank"], 3, "{out}");
        assert_eq!(out["contacts"][0]["relation"], relation);
        assert_eq!(out["contacts"][0]["shared_point"], shared);
        assert_eq!(out["contacts"][0]["point_mm"], json!([5., 0.]));
    }
    net["constraints"] = json!([{"kind":"equal_curve_radius","curves":[b,v]}]);
    assert_eq!(c.ok("sketch_dof", net.clone())["rank"], 3);
    for r in [
        json!({"kind":"tangent_curves","curves":[a,v]}),
        json!({"kind":"tangent_curves","curves":[u,u]}),
        json!({"kind":"equal_curve_radius","curves":[a,u]}),
        json!({"kind":"equal_curve_radius","curves":[b,b]}),
    ] {
        net["constraints"] = json!([r]);
        assert_eq!(
            c.call("sketch_dof", net.clone())["result"]["isError"],
            true,
            "{net}"
        );
    }
    net["points_mm"][5] = json!([-3, 0]);
    net["constraints"] = json!([{"kind":"tangent_curves","curves":[a,u]}]);
    assert_eq!(c.call("sketch_dof", net)["result"]["isError"], true);
}

#[test]
#[ignore = "Requires Inventor sample assembly and Design Data XLS"]
fn through_thread_stock() {
    let mut c = Client::new();
    let source = web_source("scissors1.iam");
    let mut cut = json!({"name":"ThreadTest","participants":["blade_main-1:1"],"direction":[0,0,1],"x_direction":[1,0,0],"origin_mm":[-23,0,-1],
        "profile":{"kind":"drill","centers_mm":[[0,0],[1000,0]],"tap":{"standard":"ISO Metric profile","designation":"M0.25x0.075","class":"6H","thread_depth_mm":1.5}}});
    let run =
        |c: &mut Client, cut: &Value| c.ok("assembly_cut_plan", json!({"source":source,"cut":cut}));
    let plan = run(&mut c, &cut);
    let e = &plan["thread_engagement"];
    assert_eq!(e["partial_depth_ok"], false, "{plan}");
    assert_eq!(e["unconfirmed_profiles"], json!([2]));
    assert!((e["continuous_mm"][0].as_f64().unwrap() - 2.).abs() < 1e-6);
    assert_eq!(e["continuous_mm"][1], 0.);
    cut["profile"]["centers_mm"] = json!([[0, 0]]);
    let plan = run(&mut c, &cut);
    assert_eq!(plan["thread_engagement"]["partial_depth_ok"], true);
    assert_eq!(plan["can_apply"], false);
    cut["profile"]["tap"]["thread_depth_mm"] = json!(2.);
    let plan = run(&mut c, &cut);
    assert_eq!(plan["thread_engagement"]["partial_depth_ok"], false);
    assert_eq!(plan["all_targets_hit"], true);
    cut["profile"]["tap"]["thread_depth_mm"] = Value::Null;
    assert!(run(&mut c, &cut)["thread_engagement"]["partial_depth_ok"].is_null());
    for v in [0., -1.] {
        cut["profile"]["tap"]["thread_depth_mm"] = json!(v);
        assert_eq!(
            c.call("assembly_cut_layout", json!({"cut":cut}))["result"]["isError"],
            true
        );
    }
}

#[test]
#[ignore = "Requires Inventor 2023 thread.xls"]
fn assembly_tapered_threads() {
    let mut c = Client::new();
    let base = json!({"name":"Pipe","participants":["P:1"],"origin_mm":[0,0,0],"direction":[0,0,1],"x_direction":[1,0,0],
        "profile":{"kind":"drill","centers_mm":[[0,0]],"tap":{"tapered":true,"standard":"NPT","designation":"1/16"}}});
    let layout = |c: &mut Client, cut: &Value| c.ok("assembly_cut_layout", json!({"cut":cut}));
    let inch = layout(&mut c, &base);
    let row = &inch["bore"]["taper"];
    assert_eq!(inch["bore"]["kind"], "tapered_tap");
    assert_eq!(inch["bore"]["diameter_source"], "reference_tap_drill");
    assert_eq!(row["metric"], false);
    for (key, expected) in [
        ("pitch_mm", 25.4 / 27.),
        ("tap_drill_mm", 0.234 * 25.4),
        ("useful_mm", 0.2711 * 25.4),
        ("runout_mm", 5. * 25.4 / 27.),
        ("taper_deg", 3.5798),
    ] {
        assert!(
            (row[key].as_f64().unwrap() - expected).abs() < 1e-8,
            "{row}"
        );
    }
    let mut metric = base.clone();
    metric["profile"]["tap"] = json!({"standard":"ISO Taper Internal","designation":"Rc 1/16","tapered":true,"left_handed":true});
    metric["pattern"] = json!({"name":"Repeat","layout":{"kind":"rectangular","columns":2,"column_spacing_mm":10.}});
    let r = layout(&mut c, &metric);
    assert_eq!(r["bore"]["taper"]["metric"], true);
    assert_eq!(r["bore"]["taper"]["useful_mm"], 7.4);
    assert_eq!(r["bore"]["taper"]["runout_mm"], 4.5);
    assert_eq!(r["bore"]["diameter_mm"], 6.);
    assert_eq!(r["layout"]["active_count"], 2);
    metric["pattern"]["layout"]["column_spacing_mm"] = json!(8.);
    assert_eq!(
        c.call("assembly_cut_layout", json!({"cut":metric}))["result"]["isError"],
        true
    );
    for extra in [
        json!({"standard":"ISO Taper","designation":"R 1/16"}),
        json!({"standard":"ISO Metric profile","designation":"M6x1"}),
        json!({"standard":"NPT","designation":"no such thread"}),
        json!({"class":"2B"}),
        json!({"thread_depth_mm":3.}),
        json!({"model_diameter":"minor"}),
        json!({"tapered":false}),
    ] {
        let mut bad = base.clone();
        bad["profile"]["tap"]
            .as_object_mut()
            .unwrap()
            .extend(extra.as_object().unwrap().clone());
        assert_eq!(
            c.call("assembly_cut_layout", json!({"cut":bad}))["result"]["isError"],
            true,
            "{bad}"
        );
    }
    for kind in ["spotface", "counterbore"] {
        let mut bad = base.clone();
        bad["profile"]["recess"] = json!({"kind":kind,"diameter_mm":12.,"depth_mm":1.});
        assert_eq!(
            c.call("assembly_cut_layout", json!({"cut":bad}))["result"]["isError"],
            true
        );
    }
    let mut sink = base.clone();
    sink["profile"]["recess"] = json!({"kind":"countersink","diameter_mm":12.,"angle_deg":90.});
    assert_eq!(layout(&mut c, &sink)["bore"]["taper"], *row);
}

#[test]
#[ignore = "Requires Inventor 2023 design data and Apprentice assembly"]
fn saved_assembly_tapered_pilot() {
    let mut c = Client::new();
    let source = web_source("scissors1.iam");
    let mut cut = json!({"name":"Npt","participants":["blade_main-1:1"],"origin_mm":[-23,0,-1],"direction":[0,0,1],"x_direction":[1,0,0],
        "profile":{"kind":"drill","centers_mm":[[0,0]],"tap":{"standard":"NPT","designation":"1/16","tapered":true}}});
    let run =
        |c: &mut Client, cut: &Value| c.ok("assembly_cut_plan", json!({"source":source,"cut":cut}));
    let taper = run(&mut c, &cut);
    assert_eq!(taper["volume_basis"], "reference_tap_drill");
    assert_eq!(taper["can_apply"], false);
    assert_eq!(
        taper["thread_engagement"]["shorter_than_useful_profiles"],
        json!([1])
    );
    assert!(taper["estimated_removed_mm3"][0].as_f64().unwrap() > 0.);
    cut["profile"].as_object_mut().unwrap().remove("tap");
    cut["profile"]["diameter_mm"] = taper["bore"]["diameter_mm"].clone();
    let pilot = run(&mut c, &cut);
    assert_eq!(
        pilot["estimated_removed_mm3"],
        taper["estimated_removed_mm3"]
    );
}

#[test]
fn thread_pair_schema() {
    let mut c = Client::new();
    let list = c.request("tools/list", json!({}));
    let tool = list["result"]["tools"]
        .as_array()
        .unwrap()
        .iter()
        .find(|v| v["name"] == "inventor_thread_engagement")
        .unwrap();
    assert_eq!(tool["annotations"]["readOnlyHint"], true);
    let invalid = json!({"source":{"path":"missing.iam"},"geometry_version":"stale","direction":[0,0,1],"pitch_mm":1.25,"pairs":[]});
    for (field, value) in [
        ("pairs", json!([])),
        ("pitch_mm", json!(0.)),
        ("direction", json!([0., 0., 0.])),
    ] {
        let mut spec = invalid.clone();
        spec[field] = value;
        let result = c.call("thread_engagement", spec.clone());
        assert_eq!(result["result"]["isError"], true, "{result}");
        assert!(
            !result["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains("File missing")
        );
    }
}

#[test]
#[ignore = "Optional nested IAM with DIN 7985 screws and DIN 934 nuts"]
fn nested_thread_pairs() {
    let Ok(root) = std::env::var("INVENTOR_TEST_NESTED") else {
        return;
    };
    let mut c = Client::new();
    let source = json!({"path":std::path::Path::new(&root).join("main_frame_assem.iam")});
    let thread = |i: usize, s: &str| json!([format!("Bolted Connection:{i}"), s]);
    let shaft = thread(1, "DIN 7985 (Z) M3.5x14-Z:1");
    let bore = thread(1, "DIN 934 - replaced by DIN EN 24032/28673/28674 M3.5:1");
    let mut member = |path: &Value, index: usize, inward: bool| {
        let faces = c.ok(
            "assembly_cut_faces",
            json!({"source":source,"occurrence":path,"body":1}),
        );
        let band = &faces["items"][index - 1]["thread_band"];
        assert_eq!(band["inward"], inward, "{}", faces["items"][index - 1]);
        (
            json!({"occurrence":path,"body":1,"face":index}),
            faces["geometry_version"].clone(),
            band["length_mm"].as_f64().unwrap(),
        )
    };
    let (outer, version, len) = member(&shaft, 23, false);
    let (inner, _, depth) = member(&bore, 2, true);
    assert!(len > 12. && depth > 2.);
    let mut spec = json!({"source":source,"geometry_version":version,"direction":[0,0,-1],"pitch_mm":0.6,
        "pairs":[{"external":outer,"internal":inner,"minimum_mm":2.}]});
    let first = c.ok("thread_engagement", spec.clone());
    assert!((first["pairs"][0]["engagement_mm"].as_f64().unwrap() - depth).abs() < 1e-6);
    spec["pairs"][0]["internal"]["exclude_mm"] = json!([0.3, 0.4]);
    let reduced = c.ok("thread_engagement", spec.clone());
    assert_eq!(reduced["below_minimum"], json!([1]));
    assert!((reduced["pairs"][0]["engagement_mm"].as_f64().unwrap() - (depth - 0.7)).abs() < 1e-6);
    spec["geometry_version"] = json!("stale");
    assert_eq!(c.call("thread_engagement", spec)["result"]["isError"], true);
}

#[test]
fn revolution_angle_changes() {
    let mut c = Client::new();
    let src = json!({"kind":"nominal","current_deg":[80,30]});
    let out = c.ok(
        "revolution_plan",
        json!({"source":src,"angles_deg":[20,120]}),
    );
    assert_eq!(out["retained_deg"], 50.);
    assert_eq!(out["added_deg"], 90.);
    assert_eq!(out["removed_deg"], 60.);
    assert_eq!(out["editable"], false);
    assert!(out.get("fingerprint").is_none());
    let out = c.ok(
        "revolution_plan",
        json!({"source":src,"angles_deg":[330,30]}),
    );
    assert_eq!(out["write_order"], json!(["primary"]));
    for a in [
        json!([0., 2.]),
        json!([1., 359.01]),
        json!([-1., 2.]),
        json!([0.000001, 2.]),
        json!([1, 2, 3]),
    ] {
        let out = c.call("revolution_plan", json!({"source":src,"angles_deg":a}));
        assert!(
            out["result"]["isError"] == true || out.get("error").is_some(),
            "{out}"
        );
    }
}

#[test]
fn ellipse_ring_and_guides() {
    let mut c = Client::new();
    let job: Value = serde_json::from_str(include_str!("../examples/ellipse_ring.json")).unwrap();
    let mut net = job["steps"][0]["input"]["network"].clone();
    let info = c.ok("sketch_dof", net.clone());
    assert_eq!(info["variables"], 8);
    assert_eq!(info["degrees_of_freedom"], 2);
    assert_eq!(info["remaining_after_suggestions"], 0);
    assert_eq!(info["suggested_dimensions"][0]["value"], 10.);
    assert_eq!(info["suggested_dimensions"][1]["value"], 6.);
    assert_eq!(info["angle_guides"].as_array().unwrap().len(), 1);
    net["constraints"]
        .as_array_mut()
        .unwrap()
        .extend(info["suggestions"].as_array().unwrap().iter().cloned());
    let closed = c.ok("sketch_dof", net.clone());
    assert_eq!(closed["dependent_constraints"], json!([]));
    assert_eq!(closed["degrees_of_freedom"], 0);
    net["constraints"]
        .as_array_mut()
        .unwrap()
        .push(json!({"kind":"ellipse_angle","ellipse":2}));
    assert_eq!(c.ok("sketch_dof", net)["dependent_constraints"], json!([8]));
    let oblique = json!({"points_mm":[[0,0]],"ellipses":[{"center":1,"major_radius_mm":5,"minor_radius_mm":3,"rotation_deg":-40}]});
    let p = c.ok("sketch_dof", oblique);
    assert_eq!(p["degrees_of_freedom"], 5);
    assert_eq!(p["suggested_dimensions"][2]["value"], 140.);
    assert_eq!(p["remaining_after_suggestions"], 0);
}
#[test]
fn ellipse_incidence() {
    let mut c = Client::new();
    let mut net = json!({"points_mm":[[0,0],[3,2.4],[5,0],[0,3.75]],"lines":[[3,4]],
        "ellipses":[{"center":1,"major_radius_mm":5,"minor_radius_mm":3}],
        "constraints":[{"kind":"on_ellipse","point":2,"ellipse":1}]});
    assert_eq!(c.ok("sketch_dof", net.clone())["degrees_of_freedom"], 10);
    net["points_mm"][2] = json!([25. / 3., 0]);
    net["constraints"]
        .as_array_mut()
        .unwrap()
        .push(json!({"kind":"tangent_ellipse","line":1,"ellipse":1}));
    let t = c.ok("sketch_dof", net.clone());
    assert_eq!(t["degrees_of_freedom"], 9);
    for (k, val) in [3., 2.4].iter().enumerate() {
        assert!((t["contacts"][0]["point_mm"][k].as_f64().unwrap() - val).abs() < 1e-8);
    }
    for rule in [
        json!({"kind":"on_ellipse","point":4,"ellipse":1}),
        json!({"kind":"ellipse_angle","ellipse":1}),
        json!({"kind":"ellipse_parallel","major":true,"line":1,"ellipse":1}),
        json!({"kind":"ellipse_radius","major":false,"ellipse":0}),
        json!({"kind":"ellipse_horizontal","major":false,"ellipse":1}),
        json!({"kind":"ellipse_axes","ellipses":[1,1],"major":[true,true],"perpendicular":false}),
    ] {
        net["constraints"] = json!([rule]);
        assert_eq!(
            c.call("sketch_dof", net.clone())["result"]["isError"],
            true,
            "{net}"
        );
    }
    net["constraints"] = json!([]);
    for (a, b) in [(2., 3.), (3., 3.), (0., 0.), (5., -3.)] {
        net["ellipses"][0]["major_radius_mm"] = json!(a);
        net["ellipses"][0]["minor_radius_mm"] = json!(b);
        assert_eq!(c.call("sketch_dof", net.clone())["result"]["isError"], true);
    }
    let duplicate = json!({"points_mm":[[1,2]],"ellipses":[{"center":1,"major_radius_mm":5,"minor_radius_mm":2,"rotation_deg":15},{"center":1,"major_radius_mm":5,"minor_radius_mm":2,"rotation_deg":195}]});
    assert_eq!(c.call("sketch_dof", duplicate)["result"]["isError"], true);
}
#[test]
fn ellipse_axis_completion() {
    let mut c = Client::new();
    let mut net = json!({"points_mm":[[0,0],[10,0]],"lines":[[1,2]],"ellipses":[{"center":1,"major_radius_mm":8,"minor_radius_mm":3,"rotation_deg":90,"construction":true}],
        "constraints":[{"kind":"ellipse_parallel","ellipse":1,"line":1,"major":false},{"kind":"ellipse_horizontal","ellipse":1,"major":false}]});
    let ready = c.ok("sketch_dof", net.clone());
    assert_eq!(ready["degrees_of_freedom"], 5);
    assert_eq!(ready["remaining_after_suggestions"], 0);
    assert_eq!(ready["angle_guides"], json!([]));
    net["constraints"] = json!([{"kind":"ground_ellipse","ellipse":1},{"kind":"ellipse_perpendicular","line":1,"ellipse":1,"major":true}]);
    let a = c.ok("sketch_dof", net.clone());
    assert_eq!(a["degrees_of_freedom"], 1);
    assert_eq!(a["remaining_after_suggestions"], 0);
    net["points_mm"][1] = json!([10, 10]);
    net["ellipses"][0]["rotation_deg"] = json!(45);
    net["constraints"] = json!([]);
    let follow = c.ok("sketch_dof", net);
    assert_eq!(follow["angle_guides"], json!([]));
    assert_eq!(follow["remaining_after_suggestions"], 0);
}

#[test]
fn spatial_ellipse_sources() {
    let mut c = Client::new();
    let mut job: Value =
        serde_json::from_str(include_str!("../examples/spatial_ellipses.json")).unwrap();
    let net = job["steps"][0]["input"]["network"].clone();
    let report = c.ok("spatial_dof", net);
    assert_eq!(report["variables"], 8);
    assert_eq!(report["intrinsic_rank"], 8);
    assert_eq!(report["degrees_of_freedom"], 0);
    assert_eq!(report["ellipse_unit_motion"], Value::Null);
    let mut free = job["steps"][1]["input"]["network"].clone();
    let p = c.ok("spatial_dof", free.clone());
    assert_eq!(p["rank_gains"], json!([8, 2]));
    assert_eq!(p["degrees_of_freedom"], 1);
    assert_eq!(
        p["mobile"],
        json!([{"point":1,"x":false,"y":true,"z":true}])
    );
    free["constraints"] = json!([]);
    free["points_mm"] = json!([]);
    let p = c.ok("spatial_dof", free);
    assert_eq!(p["degrees_of_freedom"], 8);
    assert_eq!(p["remaining_after_suggestions"], 8);
    assert_eq!(
        p["ellipse_mobile"][0]["major_axis"],
        json!([false, true, true])
    );
    assert_eq!(p["ellipse_mobile"][0]["normal"], json!([true, true, true]));
    assert_eq!(
        p["ellipse_mobile"][0]["major_endpoints_mm"],
        json!([[-5., 20., 30.], [25., 20., 30.]])
    );
    job["steps"][0]["input"]["network"]["ellipses"][0]["linked"] = json!(false);
    rejected(
        &mut c,
        job["steps"].clone(),
        "No independent full completion",
    );
}
#[test]
fn spatial_ellipse_contacts() {
    let mut c = Client::new();
    let mut net = json!({"points_mm":[[25,16,27],[25,24,33]],"lines":[[1,2]],
        "ellipses":[{"center_mm":[10,20,30],"normal":[0,-3,4],"major_axis":[2,0,0],"major_radius_mm":15,"minor_radius_mm":8}],
        "constraints":[{"kind":"tangent_ellipse","line":1,"ellipse":1}]});
    let a = c.ok("spatial_dof", net.clone());
    assert_eq!(a["rank_gains"], json!([3]));
    assert_eq!(a["degrees_of_freedom"], 11);
    assert_eq!(a["ellipse_contacts"][0]["point_mm"], json!([25., 20., 30.]));
    assert_eq!(a["ellipse_contacts"][0]["on_segment"], true);
    net["points_mm"][0] = json!([25, 28, 36]);
    assert_eq!(
        c.ok("spatial_dof", net.clone())["ellipse_contacts"][0]["on_segment"],
        false
    );
    for p in [json!([24, 28, 36]), json!([25, 28, 35])] {
        net["points_mm"][0] = p;
        assert_eq!(
            c.call("spatial_dof", net.clone())["result"]["isError"],
            true
        );
    }
}
#[test]
fn spatial_ellipse_planes() {
    let mut c = Client::new();
    let spec = json!({"center_mm":[10,20,30],"normal":[0,0,1],"major_axis":[2,0,0],"major_radius_mm":15,"minor_radius_mm":8});
    let mut net = json!({"points_mm":[],"lines":[],"ellipses":[spec]});
    let a = c.ok("spatial_dof", net.clone());
    assert_eq!(a["remaining_after_suggestions"], 6);
    assert_eq!(a["suggestions"], json!([{"kind":"ellipse_xy","ellipse":1}]));
    net["constraints"] = a["suggestions"].clone();
    let b = c.ok("spatial_dof", net.clone());
    assert_eq!(
        b["ellipse_mobile"][0]["normal"],
        json!([false, false, false])
    );
    assert_eq!(
        b["ellipse_mobile"][0]["major_axis"],
        json!([false, true, false])
    );
    for bad in [
        json!({"kind":"ellipse_yz","ellipse":1}),
        json!({"kind":"ground_ellipse","ellipse":0}),
        json!({"kind":"on_ellipse","point":1,"ellipse":1}),
        json!({"kind":"tangent_ellipse","line":1,"ellipse":2}),
    ] {
        net["constraints"] = json!([bad]);
        assert_eq!(
            c.call("spatial_dof", net.clone())["result"]["isError"],
            true
        );
    }
    net["constraints"] = json!([]);
    for (k, bad) in [
        ("major_axis", json!([0, 0, 0])),
        ("major_axis", json!([1, 0, 1])),
        ("minor_radius_mm", json!(15)),
        ("major_radius_mm", json!(4)),
        ("normal", json!([0, 0, 0])),
    ] {
        net["ellipses"][0] = spec.clone();
        net["ellipses"][0][k] = bad;
        assert_eq!(
            c.call("spatial_dof", net.clone())["result"]["isError"],
            true
        );
    }
    net["ellipses"] = json!([spec, spec]);
    net["ellipses"][1]["major_axis"] = json!([-1, 0, 0]);
    assert_eq!(c.call("spatial_dof", net)["result"]["isError"], true);
}

#[test]
fn elliptical_arch() {
    let mut c = Client::new();
    let job: Value =
        serde_json::from_str(include_str!("../examples/elliptical_arch.json")).unwrap();
    let net = job["steps"][0]["input"]["network"].clone();
    let out = c.ok("sketch_dof", net);
    assert_eq!(out["intrinsic_rank"], 2);
    assert_eq!(out["degrees_of_freedom"], 0);
    assert_eq!(out["dependent_constraints"], json!([]));
    let arc = &out["ellipse_geometry"][0]["arc"];
    assert_eq!(arc["sweep_parameter_deg"], -180.);
    assert!((arc["length_mm"].as_f64().unwrap() - 48.44224110273838).abs() < 1e-8);
    assert!((arc["segment_area_mm2"].as_f64().unwrap() - 100. * std::f64::consts::PI).abs() < 1e-8);
    assert!((arc["midpoint_mm"][1].as_f64().unwrap() - 10.).abs() < 1e-8);
    assert_eq!(out["contacts"][0]["shared_point"], 3);
    assert_eq!(out["contacts"][1]["shared_point"], 2);
}

#[test]
fn elliptical_arc_bounds() {
    let mut c = Client::new();
    let mut net = json!({"points_mm":[[0,0],[5,0],[0,3],[-5,0],[-5,4],[3,2.4]],"lines":[[4,5]],
       "ellipses":[{"center":1,"major_radius_mm":5,"minor_radius_mm":3,"arc":{"start":2,"end":3}}]});
    let out = c.ok("sketch_dof", net.clone());
    assert_eq!(out["degrees_of_freedom"], 13);
    assert_eq!(out["remaining_after_suggestions"], 0);
    for bad in [
        json!({"kind":"tangent_ellipse","line":1,"ellipse":1}),
        json!({"kind":"on_ellipse","point":4,"ellipse":1}),
    ] {
        net["constraints"] = json!([bad]);
        assert_eq!(c.call("sketch_dof", net.clone())["result"]["isError"], true);
    }
    net["constraints"] = json!([{"kind":"on_ellipse","point":6,"ellipse":1}]);
    assert_eq!(c.ok("sketch_dof", net.clone())["degrees_of_freedom"], 12);
    net["constraints"] = json!([]);
    let parent = net["ellipses"][0].clone();
    for bad in [
        json!({"start":0,"end":3}),
        json!({"start":3,"end":3}),
        json!({"start":1,"end":2}),
        json!({"start":2,"end":5}),
    ] {
        net["ellipses"][0]["arc"] = bad;
        assert_eq!(c.call("sketch_dof", net.clone())["result"]["isError"], true);
    }
    net["ellipses"] = json!([parent, parent]);
    assert_eq!(c.call("sketch_dof", net.clone())["result"]["isError"], true);
    net["ellipses"][1]["arc"] = json!({"start":2,"end":4});
    assert_eq!(c.call("sketch_dof", net.clone())["result"]["isError"], true);
    net["ellipses"][1]["arc"] = json!({"start":2,"end":3,"counterclockwise":false});
    let report = c.ok("sketch_dof", net);
    assert_eq!(
        report["ellipse_geometry"][1]["arc"]["sweep_parameter_deg"],
        -270.
    );
    assert_eq!(report["intrinsic_rank"], 4);
}

#[test]
fn elliptical_shared_normals() {
    let mut c = Client::new();
    let mut net = json!({"points_mm":[[0,0],[0,3],[5,0],[7,0],[7,-2]],"lines":[],
        "ellipses":[{"center":1,"major_radius_mm":5,"minor_radius_mm":3,"arc":{"start":2,"end":3,"counterclockwise":false}}],
        "arcs":[{"center":4,"start":3,"end":5}],
        "constraints":[{"kind":"tangent_ends","curves":[{"kind":"ellipse","index":1},{"kind":"arc","index":1}]}]});
    let p = c.ok("sketch_dof", net.clone());
    assert_eq!(p["intrinsic_rank"], 3);
    assert_eq!(p["rank"], 4);
    assert_eq!(p["contacts"][0]["shared_point"], 3);
    assert_eq!(p["contacts"][0]["relation"], "external");
    net["arcs"] = json!([]);
    net["points_mm"][3] = json!([8, 0]);
    net["points_mm"][4] = json!([8, -1]);
    net["ellipses"].as_array_mut().unwrap().push(
        json!({"center":4,"major_radius_mm":3,"minor_radius_mm":1,"arc":{"start":3,"end":5}}),
    );
    net["constraints"][0]["curves"][1] = json!({"kind":"ellipse","index":2});
    let p = c.ok("sketch_dof", net.clone());
    assert_eq!(p["rank"], 5);
    assert_eq!(p["intrinsic_rank"], 4);
    assert_eq!(p["dependent_constraints"], json!([]));
    net["points_mm"][3] = json!([5, 1]);
    net["points_mm"][4] = json!([8, 1]);
    assert_eq!(c.call("sketch_dof", net)["result"]["isError"], true);
}

#[test]
fn fixed_elliptical_arc() {
    let mut c = Client::new();
    let mut net = json!({"points_mm":[[0,0],[5,0],[0,3]],"lines":[],
        "ellipses":[{"center":1,"major_radius_mm":5,"minor_radius_mm":3,"arc":{"start":2,"end":3}}]});
    let p = c.ok("sketch_dof", net.clone());
    assert_eq!(p["degrees_of_freedom"], 7);
    net["constraints"] = p["suggestions"].clone();
    let done = c.ok("sketch_dof", net.clone());
    assert_eq!(done["degrees_of_freedom"], 0);
    assert_eq!(done["dependent_constraints"], json!([]));
    net["constraints"] = json!([{"kind":"ground_ellipse","ellipse":1}]);
    let fixed = c.ok("sketch_dof", net.clone());
    assert_eq!(fixed["degrees_of_freedom"], 2);
    assert_eq!(fixed["dependent_constraints"], json!([]));
    assert_eq!(
        fixed["suggestions"],
        json!([
            {"kind":"horizontal_align","points":[1,2]},
            {"kind":"vertical_align","points":[1,3]}
        ])
    );
    net["constraints"]
        .as_array_mut()
        .unwrap()
        .extend(fixed["suggestions"].as_array().unwrap().clone());
    let locked = c.ok("sketch_dof", net);
    assert_eq!(locked["degrees_of_freedom"], 0);
    assert_eq!(locked["dependent_constraints"], json!([]));
}

#[test]
fn spatial_trim_and_ground() {
    let mut c = Client::new();
    let job: Value =
        serde_json::from_str(include_str!("../examples/spatial_elliptical_arcs.json")).unwrap();
    let mut net = job["steps"][0]["input"]["network"].clone();
    let a = c.ok("spatial_dof", net.clone());
    assert_eq!(a["intrinsic_rank"], 14);
    assert_eq!(a["degrees_of_freedom"], 0);
    assert_eq!(a["ellipse_arcs"][0]["sweep_parameter_deg"], -90.);
    assert!(a["ellipse_mobile"][0].get("area_mm2").is_none());
    let s = &a["ellipse_arcs"][0];
    assert!(
        (s["segment_area_mm2"].as_f64().unwrap() - 60. * (std::f64::consts::FRAC_PI_2 - 1.)).abs()
            < 1e-8
    );
    assert!((s["chord_mm"].as_f64().unwrap() - 17.).abs() < 1e-8);
    net["ellipses"][0]["linked"] = json!(false);
    net["ellipses"][0]["arc"]["counterclockwise"] = json!(true);
    let b = c.ok("spatial_dof", net);
    assert_eq!(b["intrinsic_rank"], 4);
    assert_eq!(b["degrees_of_freedom"], 10);
    assert_eq!(b["ellipse_arcs"][0]["sweep_parameter_deg"], 270.);
    assert!(
        (b["ellipse_arcs"][0]["length_mm"].as_f64().unwrap()
            - 3. * s["length_mm"].as_f64().unwrap())
        .abs()
            < 1e-8
    );
    let tail = c.ok("spatial_dof", job["steps"][1]["input"]["network"].clone());
    assert_eq!(tail["rank_gains"], json!([10, 2, 1]));
    assert_eq!(tail["degrees_of_freedom"], 0);
    assert_eq!(tail["ellipse_contacts"][0]["line_fraction"], 0.);
}
#[test]
fn spatial_trim_bounds() {
    let mut c = Client::new();
    let e = json!({"center_mm":[0,0,0],"normal":[0,0,1],"major_axis":[1,0,0],"major_radius_mm":10,"minor_radius_mm":5,"arc":{"start":1,"end":2}});
    let mut net = json!({"points_mm":[[0,-5,0],[0,5,0],[10,0,0],[-10,0,0],[-10,1,0],[-10,-1,0]],"lines":[[5,6]],"ellipses":[e],"constraints":[{"kind":"on_ellipse","ellipse":1,"point":3}]});
    assert_eq!(c.ok("spatial_dof", net.clone())["rank_gains"], json!([2]));
    for r in [
        json!({"kind":"on_ellipse","ellipse":1,"point":4}),
        json!({"kind":"on_ellipse","ellipse":1,"point":2}),
        json!({"kind":"tangent_ellipse","ellipse":1,"line":1}),
    ] {
        net["constraints"] = json!([r]);
        assert_eq!(
            c.call("spatial_dof", net.clone())["result"]["isError"],
            true
        );
    }
    net["constraints"] = json!([]);
    for id in [0, 1, 5, 7] {
        net["ellipses"][0]["arc"]["end"] = json!(id);
        assert_eq!(
            c.call("spatial_dof", net.clone())["result"]["isError"],
            true
        );
    }
    net["ellipses"] = json!([e, e]);
    net["ellipses"][1]["normal"] = json!([0, 0, -1]);
    net["ellipses"][1]["major_axis"] = json!([-1, 0, 0]);
    assert_eq!(
        c.ok("spatial_dof", net.clone())["ellipse_arcs"]
            .as_array()
            .unwrap()
            .len(),
        2
    );
    assert_eq!(
        c.ok(
            "validate_model",
            json!({"steps":[{"op":"constrained_path","input":{"name":"Complement","network":net}}]})
        )["valid"],
        true
    );
    net["ellipses"][1]["arc"]["counterclockwise"] = json!(false);
    assert_eq!(c.call("spatial_dof", net)["result"]["isError"], true);
}
#[test]
fn spatial_trim_joints() {
    let mut c = Client::new();
    let mut net = json!({
        "points_mm":[[10,0,0],[0,5,0],[10,2,2],[10,4,0],[11,6,3]],
        "lines":[],"control_splines":[[5,4,1]],
        "ellipses":[{"center_mm":[0,0,0],"normal":[0,0,1],"major_axis":[1,0,0],"major_radius_mm":10,"minor_radius_mm":5,"arc":{"start":1,"end":2}}],
        "curves":[{"kind":"arc","center_mm":[10,0,2],"normal":[1,0,0],"start":1,"end":3}],
        "constraints":[{"kind":"tangent_ellipse_arc","ellipse":1,"curve":1},{"kind":"tangent_ellipse_spline","ellipse":1,"spline":1}]});
    let a = c.ok("spatial_dof", net.clone());
    assert_eq!(a["rank_gains"], json!([2, 2]));
    assert_eq!(a["intrinsic_rank"], 8);
    assert_eq!(a["degrees_of_freedom"], 17);
    net["points_mm"][3] = json!([11, 4, 0]);
    assert_eq!(
        c.call("spatial_dof", net.clone())["result"]["isError"],
        true
    );
    net["control_splines"][0] = json!([5, 4, 2]);
    assert_eq!(
        c.call("spatial_dof", net.clone())["result"]["isError"],
        true
    );
    net["ellipses"][0]["arc"] = Value::Null;
    assert_eq!(c.call("spatial_dof", net)["result"]["isError"], true);
}

fn joint_fixture(i: usize) -> Value {
    let job: Value = serde_json::from_str(include_str!("../examples/spatial_joints.json")).unwrap();
    job["steps"][i]["input"]["network"].clone()
}
#[test]
fn spatial_ellipse_pairs() {
    let mut c = Client::new();
    let mut net = joint_fixture(0);
    let a = c.ok("spatial_dof", net.clone());
    assert_eq!(a["intrinsic_rank"], 18);
    assert_eq!(a["degrees_of_freedom"], 5);
    assert_eq!(a["rank_gains"], json!([2]));
    assert_eq!(a["ellipse_contacts"][0]["shared_point"], 2);
    net["constraints"] = json!([]);
    let preview = c.ok("spatial_joints", json!({"network":net}));
    assert_eq!(preview["degrees_of_freedom"], 7);
    assert_eq!(preview["added_constraints"], 0);
    assert_eq!(preview["suggestions"], joint_fixture(0)["constraints"]);
    assert_eq!(preview["joints"][0]["continuity"], "g1");
    assert!(
        (preview["joints"][0]["curvature_gap_per_mm"]
            .as_f64()
            .unwrap()
            - 0.4f64.hypot(0.5))
        .abs()
            < 1e-10
    );
    let applied = c.ok(
        "spatial_joints",
        json!({"network":net,"constrain_tangencies":true}),
    );
    assert_eq!(applied["degrees_of_freedom"], 5);
    assert_eq!(
        applied["network"]["constraints"],
        joint_fixture(0)["constraints"]
    );
    net["ellipses"][0]["linked"] = json!(true);
    let blocked = c.ok("spatial_joints", json!({"network":net}));
    assert_eq!(blocked["can_create"], false);
    rejected(
        &mut c,
        json!([{"op":"constrained_path","input":{"name":"Conflict","network":net}}]),
        "independent linked sources",
    );
    let mut closed = joint_fixture(1);
    let o = c.ok("spatial_joints", json!({"network":closed}));
    assert_eq!(o["degrees_of_freedom"], 14);
    assert_eq!(o["open_points"], json!([]));
    assert_eq!(o["components"][0]["closed"], true);
    assert_eq!(o["joints"][0]["constraint_status"], "two_shared_ends");
    assert_eq!(o["joints"][1]["g2"], true);
    closed["constraints"] = joint_fixture(0)["constraints"].clone();
    assert_eq!(c.call("spatial_dof", closed)["result"]["isError"], true);
}

#[test]
fn spatial_gap_preview_and_mapping() {
    let mut c = Client::new();
    let mut net = json!({"points_mm":[[0,0,0],[2,0,0],[2.02,0,0],[5,0,0],[5,0,0],[5,3,0]],"lines":[[1,2],[4,3],[5,6]],
        "constraints":[{"kind":"ground","point":6},{"kind":"distance","points":[1,5]}]});
    let raw = c.ok("spatial_joints", json!({"network":net}));
    assert!(raw["network"].is_null());
    assert_eq!(raw["remaining_coincident_points"], json!([[4, 5]]));
    assert_eq!(raw["original_gap_count"], 2);
    assert_eq!(raw["original_gaps"][0]["points"], json!([4, 5]));
    let plan = c.ok(
        "spatial_joints",
        json!({"network":net,"merge_points":[[5,4],[2,3]],"constrain_tangencies":true}),
    );
    assert_eq!(plan["point_map"], json!([1, 2, 2, 3, 3, 4]));
    assert_eq!(plan["network"]["lines"], json!([[1, 2], [3, 2], [3, 4]]));
    assert_eq!(plan["open_points"], json!([1, 4]));
    assert_eq!(plan["components"][0]["ordered"][1]["reversed"], true);
    assert_eq!(plan["joints"][0]["continuity"], "g2");
    assert_eq!(plan["joints"][1]["continuity"], "corner");
    assert_eq!(
        plan["network"]["constraints"],
        json!([{"kind":"ground","point":4},{"kind":"distance","points":[1,3]},{"kind":"collinear","lines":[1,2]}])
    );
    assert_eq!(plan["can_create"], true);
    let solved = c.ok("spatial_dof", plan["network"].clone());
    assert_eq!(solved["degrees_of_freedom"], plan["degrees_of_freedom"]);
    for r in [
        json!({"kind":"length","line":2}),
        json!({"kind":"ground","point":3}),
        json!({"kind":"distance_x","point":3}),
        json!({"kind":"distance","points":[1,3]}),
    ] {
        net["constraints"] = json!([r]);
        assert_eq!(
            c.call(
                "spatial_joints",
                json!({"network":net,"merge_points":[[2,3]]})
            )["result"]["isError"],
            true
        );
    }
    net["constraints"] = json!([]);
    for pairs in [
        json!([[2, 3], [3, 2]]),
        json!([[2, 1]]),
        json!([[0, 2]]),
        json!([[1, 25]]),
        json!([[1, 3]]),
    ] {
        assert_eq!(
            c.call(
                "spatial_joints",
                json!({"network":net,"merge_points":pairs})
            )["result"]["isError"],
            true
        );
    }
}

#[test]
fn spatial_mixed_chain() {
    let mut c = Client::new();
    let mut net = joint_fixture(2);
    let expected = net["constraints"].take();
    let points = net["points_mm"].as_array_mut().unwrap();
    points.extend([json!([0.01, 0, 0]), json!([5, 5, 0]), json!([5, 9, 8.02])]);
    net["lines"] = json!([[1, 7]]);
    net["ellipses"][0]["arc"]["start"] = json!(8);
    net["control_splines"] = json!([[9, 5, 6]]);
    let merged = c.ok(
        "spatial_joints",
        json!({"network":net,"merge_points":[[2,7],[3,8],[4,9]],"constrain_tangencies":true}),
    );
    assert_eq!(merged["suggestions"], expected);
    assert_eq!(merged["degrees_of_freedom"], 18);
    let pts = |n: &Value| serde_json::from_value::<Vec<[f64; 3]>>(n["points_mm"].clone()).unwrap();
    assert_eq!(pts(&merged["network"]), pts(&joint_fixture(2)));
    assert_eq!(merged["network"]["control_splines"], json!([[4, 5, 6]]));
    assert_eq!(merged["joints"][2]["g2"], Value::Null);
    assert_eq!(
        merged["components"][0]["ordered"].as_array().unwrap().len(),
        4
    );
    assert_eq!(c.ok("validate_model",json!({"steps":[{"op":"constrained_path","input":{"name":"Fixed","network":merged["network"]}}]}))["valid"],true);
    let again = c.ok(
        "spatial_joints",
        json!({"network":merged["network"],"constrain_tangencies":true}),
    );
    assert_eq!(again["suggestions"], json!([]));
    assert_eq!(again["network"], merged["network"]);
}
#[test]
fn spatial_branch_cusp_and_components() {
    let mut c = Client::new();
    let n = json!({"points_mm":[[0,0,0],[1,0,0],[0,1,0],[0,0,1],[2,0,0],[3,0,0],[2.5,0,0]],"lines":[[1,2],[1,3],[1,4],[5,6],[6,7]],
        "curves":[{"kind":"circle","center_mm":[20,20,20],"radius_mm":12,"normal":[1,0,0]}]});
    let p = c.ok(
        "spatial_joints",
        json!({"network":n,"constrain_tangencies":true}),
    );
    assert_eq!(p["components"].as_array().unwrap().len(), 3);
    assert_eq!(p["components"][0]["branch_points"], json!([1]));
    assert_eq!(p["components"][0]["ordered"], json!([]));
    assert_eq!(p["components"][2]["closed"], true);
    assert_eq!(p["joints"][0]["continuity"], "cusp");
    assert_eq!(p["suggestions"], json!([]));
    assert_eq!(
        c.call(
            "spatial_joints",
            json!({"network":n,"max_gap_mm":5,"merge_points":[[1,4]]})
        )["result"]["isError"],
        true
    );
}

#[test]
fn rod_path_repair_plan() {
    let mut c = Client::new();
    let job: Value = serde_json::from_str(include_str!("../examples/spatial_repair.json")).unwrap();
    let net = &job["steps"][1]["input"]["network"];
    let req =
        json!({"network":net,"merge_points":[[2,3]],"max_gap_mm":0.05,"constrain_tangencies":true});
    let p = c.ok("spatial_joints", req.clone());
    assert_eq!(p["point_map"], json!([1, 2, 2, 3]));
    assert_eq!(p["original_dof"], 6);
    assert_eq!(p["after_merge_dof"], 3);
    assert_eq!(p["degrees_of_freedom"], 1);
    assert_eq!(p["network"]["lines"], json!([[1, 2], [2, 3]]));
    assert_eq!(
        p["suggestions"],
        json!([{"kind":"collinear","lines":[1,2]}])
    );
    assert_eq!(p["network"]["constraints"][2], net["constraints"][2]);
    let mut result = job.clone();
    result["steps"][1]["input"]["network"] = p["network"].clone();
    assert_eq!(c.ok("validate_model", result)["valid"], true);
    let mut wrong = req.clone();
    wrong["merge_points"] = json!([[3, 2]]);
    assert_eq!(c.call("spatial_joints", wrong)["result"]["isError"], true);
    let mut too_far = req;
    too_far["max_gap_mm"] = json!(0.01);
    assert_eq!(c.call("spatial_joints", too_far)["result"]["isError"], true);
}

#[test]
fn spatial_repair_request_contract() {
    let mut c = Client::new();
    let tools = c.request("tools/list", json!({}));
    let spec = |name: &str| {
        tools["result"]["tools"]
            .as_array()
            .unwrap()
            .iter()
            .find(|t| t["name"] == name)
            .unwrap()
    };
    let plan = spec("inventor_spatial_repair_plan");
    let apply = spec("inventor_repair_spatial_path");
    assert_eq!(plan["annotations"]["readOnlyHint"], true);
    assert_ne!(apply["annotations"]["readOnlyHint"], true);
    assert_eq!(apply["inputSchema"]["additionalProperties"], false);
    let invalid = json!({"repair":{"document_id":"offline-only","path":"RodPath","merge_points":[[1,2,3]]},"commit":false,"fingerprint":"unused"});
    for payload in [
        invalid,
        json!({"repair":{"document_id":"offline-only","path":"RodPath"},"commit":true}),
        json!({"repair":{},"fingerprint":"x","commit":"yes"}),
    ] {
        let response = c.call("repair_spatial_path", payload);
        assert!(
            response.get("error").is_some() || response["result"]["isError"] == true,
            "{response}"
        );
    }
}

fn spatial_fit_job() -> Value {
    serde_json::from_str(include_str!("../examples/spatial_fit_splines.json")).unwrap()
}
fn scenario_fit_splines(c: &mut Client) {
    let built = c.ok("build_model", spatial_fit_job());
    let doc = &built["document"]["document_id"];
    let steps = &built["result"]["steps"];
    let size = &steps[0]["dimensions"][0];
    assert_eq!(size["name"], "GuideChord_1");
    for (i, (name, method, dof)) in [
        ("FitGuide", "smooth", 14),
        ("FitLoop", "sweet", 0),
        ("FitDatum", "acad", 0),
    ]
    .into_iter()
    .enumerate()
    {
        let r = c.ok(
            "inspect_spatial_freedom",
            json!({"document_id":doc,"path":name}),
        );
        let f = &r["network"]["fit_splines"][0];
        assert_eq!(f["points"].as_array().unwrap().len(), 4);
        assert_eq!(f["method"], method);
        assert_eq!(f["closed"], i == 1);
        assert_eq!(f["construction"], i == 2);
        assert_eq!(r["analysis"]["degrees_of_freedom"], dof, "{r}");
        assert_eq!(steps[i]["fully_constrained"], dof == 0);
        let info = c.ok(
            "spatial_entities",
            json!({"document_id":doc,"path":name,"kind":"spline"}),
        );
        let item = &info["items"][0];
        assert_eq!(item["method"], method, "{info}");
        assert_eq!(item["closed"], i == 1);
        assert!(
            item["fit_details"]
                .as_array()
                .unwrap()
                .iter()
                .all(|v| v["handle_active"] == false)
        );
        for k in ["start_tangent", "end_tangent"] {
            let t = item[k].as_array().unwrap();
            assert!((t.iter().map(|v| v.as_f64().unwrap().powi(2)).sum::<f64>() - 1.).abs() < 1e-7);
        }
        let bound = r["analysis"]["fit_spline_mobile"][0]["length_lower_bound_mm"]
            .as_f64()
            .unwrap();
        let len = item["length_mm"].as_f64().unwrap();
        assert!(
            len > bound && (len - r["fit_spline_lengths_mm"][0].as_f64().unwrap()).abs() < 1e-5
        );
    }
    let read = json!({"document_id":doc,"path":"FitGuide"});
    let before = c.ok("inspect_spatial_freedom", read.clone());
    let keep = &before["network"]["lines"][0][0];
    let drop = &before["network"]["fit_splines"][0]["points"][3];
    let preview = c.ok(
        "spatial_repair_plan",
        json!({"document_id":doc,"path":"FitGuide","merge_points":[[keep,drop]]}),
    );
    assert_eq!(preview["can_apply"], true, "{preview}");
    let mut edit = json!({"repair":preview["request"],"fingerprint":preview["fingerprint"]});
    let trial = c.ok("repair_spatial_path", edit.clone());
    assert_eq!(trial["rollback_verified"], true);
    assert_eq!(trial["fits"], true, "{trial}");
    edit["commit"] = json!(true);
    let post = c.ok("repair_spatial_path", edit);
    assert_eq!(post["result"]["degrees_of_freedom"], 11);
    assert_eq!(post["result"]["dimensions_preserved"], 1);
    c.ok("set_length",json!({"document_id":doc,"name":size["name"],"expected_expression":size["expression"],"value_mm":22}));
    let r = c.ok("inspect_spatial_freedom", read);
    assert_eq!(
        r["network"]["fit_splines"][0]["points"][3],
        r["network"]["lines"][0][0]
    );
    assert!(
        (r["analysis"]["fit_spline_mobile"][0]["chords"][0]["mm"]
            .as_f64()
            .unwrap()
            - 22.)
            .abs()
            < 1e-5
    );
}

#[test]
fn fit_spline_open_closed_and_datum() {
    let mut c = Client::new();
    let job = spatial_fit_job();
    for (i, (dof, n)) in [(14, 3), (12, 4), (0, 3)].into_iter().enumerate() {
        let mut net = job["steps"][i]["input"]["network"].clone();
        let analysis = c.ok("spatial_dof", net.clone());
        assert_eq!(analysis["degrees_of_freedom"], dof);
        let fit = &analysis["fit_spline_mobile"][0];
        assert_eq!(fit["chords"].as_array().unwrap().len(), n);
        assert_eq!(fit["fit_points"].as_array().unwrap().len(), 4);
        if i == 0 {
            assert_eq!(fit["chords"][0]["mm"], 20.);
            assert_eq!(fit["chords"][0]["length_mobile"], false);
            assert_eq!(fit["chords"][1]["length_mobile"], true);
        } else if i == 1 {
            assert_eq!(fit["chords"][3]["points"], json!([4, 1]));
            assert_eq!(fit["method"], "sweet");
            net["constraints"] = analysis["suggestions"].clone();
            let full = c.ok("spatial_dof", net.clone());
            assert_eq!(full["degrees_of_freedom"], 0);
            assert_eq!(full["dependent_constraints"], json!([]));
        } else {
            assert_eq!(analysis["rank_gains"], json!([12]));
            assert_eq!(analysis["mobile"], json!([]));
        }
        let topo = c.ok("spatial_joints", json!({"network":net}));
        assert_eq!(topo["components"].as_array().unwrap().len(), [2, 1, 0][i]);
        if i == 1 {
            assert_eq!(topo["components"][0]["closed"], true);
            assert_eq!(topo["open_points"], json!([]));
        }
    }
}
#[test]
fn fit_spline_merge_and_ground_guard() {
    let mut c = Client::new();
    let mut net = spatial_fit_job()["steps"][0]["input"]["network"].clone();
    let req = |n: &Value| json!({"network":n,"merge_points":[[5,4]],"constrain_tangencies":true});
    let p = c.ok("spatial_joints", req(&net));
    assert_eq!(p["components"].as_array().unwrap().len(), 1);
    assert_eq!(p["degrees_of_freedom"], 11);
    assert_eq!(
        p["network"]["fit_splines"][0]["points"],
        json!([1, 2, 3, 4])
    );
    assert_eq!(p["network"]["lines"], json!([[4, 5]]));
    assert_eq!(p["joints"][0]["continuity"], "unknown");
    assert_eq!(p["joints"][0]["segments"][1]["kind"], "fit_spline");
    assert_eq!(p["joints"][0]["bend_deg"], Value::Null);
    assert_eq!(p["suggestions"], json!([]));
    for rules in [
        json!([{"kind":"ground_fit_spline","spline":1}]),
        json!([{"kind":"distance","points":[3,4]}]),
    ] {
        net["constraints"] = rules;
        assert_eq!(
            c.call("spatial_joints", req(&net))["result"]["isError"],
            true
        );
    }
}
#[test]
fn fit_spline_invalid_inputs() {
    let mut c = Client::new();
    for (fits, why) in [
        (
            json!([{"points":[1,2,3,1],"closed":true}]),
            "Repeated fit point",
        ),
        (json!([{"points":[1,2,3],"closed":true}]), "noncollinear"),
        (json!([{"points":[1,2],"closed":true}]), "3 to 64"),
        (json!([{"points":[1,0,4]}]), "Invalid index"),
        (
            json!([{"points":[1,2,4]},{"points":[4,2,1]}]),
            "Duplicate fit",
        ),
        (
            json!([{"points":[1,2,4],"closed":true},{"points":[2,1,4],"closed":true}]),
            "Duplicate fit",
        ),
        (json!(vec![json!({"points":[1,2,4]}); 17]), "16 fit splines"),
    ] {
        rejected(
            &mut c,
            json!([{"op":"constrained_path","input":{"name":"BadFit","network":{
            "points_mm":[[1,0,0],[2,0,0],[3,0,0],[1,1,2]],"lines":[],"fit_splines":fits}}}]),
            why,
        );
    }
    let mut input = spatial_fit_job()["steps"][2].clone();
    input["input"]["network"]["constraints"]
        .as_array_mut()
        .unwrap()
        .push(json!({"kind":"distance","points":[1,2]}));
    rejected(&mut c, json!([input]), "Dependent");
}

fn control_loop_job() -> Value {
    serde_json::from_str(include_str!("../examples/spatial_control_loops.json")).unwrap()
}
fn scenario_control_loops(c: &mut Client) {
    let built = c.ok("build_model", control_loop_job());
    let doc = &built["document"]["document_id"];
    let steps = &built["result"]["steps"];
    let req = json!({"document_id":doc,"path":"ControlLoop"});
    let read = c.ok("inspect_spatial_freedom", req.clone());
    assert_eq!(read["network"]["lines"], json!([]));
    assert_eq!(read["analysis"]["degrees_of_freedom"], 11);
    assert_eq!(
        read["network"]["control_splines"][0]["points"]
            .as_array()
            .unwrap()
            .len(),
        5
    );
    assert_eq!(read["network"]["control_splines"][0]["closed"], true);
    let geom = &read["control_geometry"][0];
    assert_eq!(geom["closed"], true);
    assert!(geom["periodic"].is_boolean());
    assert!(geom["endpoint_gap_mm"].as_f64().unwrap() <= 1e-5);
    let parameter = &steps[0]["dimensions"][0];
    assert_eq!(parameter["name"], "LoopEdge_1");
    c.ok("set_length",json!({"document_id":doc,"name":parameter["name"],"expected_expression":parameter["expression"],"value_mm":22}));
    let next = c.ok("inspect_spatial_freedom", req.clone());
    assert_ne!(read["fingerprint"], next["fingerprint"]);
    let mm = next["analysis"]["spline_mobile"][0]["polygon_edges"][4]["mm"]
        .as_f64()
        .unwrap();
    assert!((mm - 22.).abs() < 1e-5);
    assert_eq!(next["can_complete"], true, "{next}");
    let mut finish = req.clone();
    finish["fingerprint"] = next["fingerprint"].clone();
    c.ok("complete_spatial_freedom", finish);
    let done = c.ok("inspect_spatial_freedom", req);
    assert_eq!(done["analysis"]["degrees_of_freedom"], 0);
    assert_eq!(done["control_geometry"][0]["closed"], true);
    let path = json!({"document_id":doc,"path":"ReferenceLoop"});
    let before = c.ok("inspect_spatial_freedom", path.clone());
    assert_eq!(before["network"]["lines"].as_array().unwrap().len(), 2);
    assert_eq!(before["analysis"]["degrees_of_freedom"], 12);
    let pairs = c.ok("spatial_joints", json!({"network":before["network"]}));
    assert_eq!(pairs["original_gap_count"], 1);
    let mut spec = path.clone();
    spec["merge_points"] = json!([pairs["original_gaps"][0]["points"]]);
    let preview = c.ok("spatial_repair_plan", spec);
    assert_eq!(preview["can_apply"], true, "{preview}");
    let mut edit = json!({"repair":preview["request"],"fingerprint":preview["fingerprint"]});
    let trial = c.ok("repair_spatial_path", edit.clone());
    assert_eq!(trial["fits"], true, "{trial}");
    assert_eq!(trial["rollback_verified"], true);
    edit["commit"] = json!(true);
    c.ok("repair_spatial_path", edit);
    let repaired = c.ok("inspect_spatial_freedom", path);
    assert_eq!(repaired["analysis"]["degrees_of_freedom"], 9);
    assert_eq!(before["control_geometry"], repaired["control_geometry"]);
    let info = c.ok(
        "spatial_entities",
        json!({"document_id":doc,"path":"EditableLoop","kind":"control_spline"}),
    );
    let item = &info["items"][0];
    assert_eq!(item["closed"], true);
    assert_eq!(item["construction"], false);
    assert!(item["endpoint_gap_mm"].as_f64().unwrap() < 1e-5);
    for (i, expected) in [38., 16., 22.].into_iter().enumerate() {
        assert!((item["control_points_mm"][2][i].as_f64().unwrap() - expected).abs() < 1e-5);
    }
    let length = |o: &Value| o["length_mm"].as_f64().unwrap();
    assert!((length(&steps[2]["control_spline"]) - length(item)).abs() > 0.01);
    assert!((length(&steps[3]["control_spline"]) - length(item)).abs() < 1e-5);
}

#[test]
fn control_loop_edges_and_completion() {
    let mut c = Client::new();
    let mut net = control_loop_job()["steps"][0]["input"]["network"].clone();
    let report = c.ok("spatial_dof", net.clone());
    assert_eq!(report["variables"], 15);
    assert_eq!(report["rank_gains"], json!([3, 1]));
    assert_eq!(report["degrees_of_freedom"], 11);
    let spline = &report["spline_mobile"][0];
    assert_eq!(spline["closed"], true);
    assert_eq!(spline["controls"].as_array().unwrap().len(), 5);
    assert_eq!(spline["polygon_edges"].as_array().unwrap().len(), 5);
    for key in [
        "start_direction",
        "end_direction",
        "start_direction_mobile",
        "end_direction_mobile",
    ] {
        assert!(spline[key].is_null());
    }
    let seam = &spline["polygon_edges"][4];
    assert_eq!(seam["points"], json!([5, 1]));
    assert_eq!(seam["mm"], 20.);
    assert_eq!(seam["length_mobile"], false);
    assert_eq!(seam["direction_mobile"], true);
    assert_eq!(seam["direction"], json!([0., -0.6, -0.8]));
    let path = c.ok("spatial_joints", json!({"network":net}));
    assert_eq!(path["original_open_points"], json!([]));
    assert_eq!(path["components"][0]["closed"], true);
    assert_eq!(
        path["components"][0]["segments"][0]["kind"],
        "control_spline"
    );
    assert_eq!(
        path["network"]["control_splines"][0]["points"],
        json!([1, 2, 3, 4, 5])
    );
    net["constraints"]
        .as_array_mut()
        .unwrap()
        .extend(report["suggestions"].as_array().unwrap().clone());
    let solved = c.ok("spatial_dof", net);
    assert_eq!(solved["dependent_constraints"], json!([]));
    assert_eq!(solved["degrees_of_freedom"], 0);
    for edge in solved["spline_mobile"][0]["polygon_edges"]
        .as_array()
        .unwrap()
    {
        assert_eq!(edge["length_mobile"], false);
        assert_eq!(edge["direction_mobile"], false);
    }
}

#[test]
fn mixed_control_splines_and_construction() {
    let mut c = Client::new();
    let net = control_loop_job()["steps"][1]["input"]["network"].clone();
    let merged = c.ok(
        "spatial_joints",
        json!({"network":net,"merge_points":[[6,7]]}),
    );
    assert_eq!(merged["components"].as_array().unwrap().len(), 1);
    assert_eq!(merged["original_dof"], 12);
    assert_eq!(merged["degrees_of_freedom"], 9);
    assert_eq!(merged["network"]["control_splines"], net["control_splines"]);
    let mixed = json!({"points_mm":[[0,0,0],[1,0,0],[2,0,0],[3,1,1],[1,1,1],[2,0,2],[3,1,2],[3,2,1]],
        "lines":[[1,2]],"control_splines":[[2,3,4],{"points":[3,5,6,7],"closed":true},{"points":[2,5,8],"construction":true}]});
    let path = c.ok(
        "spatial_joints",
        json!({"network":mixed,"constrain_tangencies":true}),
    );
    assert_eq!(path["components"].as_array().unwrap().len(), 2);
    assert_eq!(path["open_points"], json!([1, 4]));
    assert_eq!(
        path["suggestions"],
        json!([{"kind":"tangent_spline","line":1,"spline":1}])
    );
    assert_eq!(path["components"][1]["segments"][0]["index"], 2);
    assert_eq!(path["network"]["control_splines"][0], json!([2, 3, 4]));
    assert_eq!(
        c.ok("spatial_dof", path["network"].clone())["degrees_of_freedom"],
        22
    );
}
#[test]
fn closed_control_loop_guards() {
    let mut c = Client::new();
    let base = json!({"points_mm":[[0,0,0],[1,0,0],[2,0,0],[3,1,1],[1,1,1],[2,0,2]],"lines":[[1,2]],"control_splines":[{"points":[2,3,4,5],"closed":true},[2,3,6]]});
    for rule in [
        json!({"kind":"tangent_spline","line":1,"spline":1}),
        json!({"kind":"tangent_splines","splines":[1,2]}),
        json!({"kind":"tangent_spline_arc","curve":1,"spline":1}),
    ] {
        let mut net = base.clone();
        net["constraints"] = json!([rule]);
        let fail = c.call("spatial_dof", net);
        assert!(
            fail["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains("no endpoint"),
            "{fail}"
        );
    }
    for (specs, why) in [
        (json!([{"points":[1,2,3],"closed":true}]), "noncollinear"),
        (
            json!([{"points":[1,2,4,1],"closed":true}]),
            "Repeated control",
        ),
        (
            json!([{"points":[1,2,4,5],"closed":true},{"points":[4,2,1,5],"closed":true}]),
            "Duplicate control",
        ),
        (
            json!([{"points":[1,2,4,5],"closed":true},{"points":[4,5,1,2],"closed":true}]),
            "Duplicate control",
        ),
        (json!([{"points":[1,2,4]},[4,2,1]]), "Duplicate control"),
    ] {
        let mut net = base.clone();
        net["control_splines"] = specs;
        rejected(
            &mut c,
            json!([{"op":"constrained_path","input":{"name":"ControlGuard","network":net}}]),
            why,
        );
    }
    for (points, closed, why) in [
        (
            json!([[1, 2, 3], [0, 0, 0], [2, 4, 6]]),
            true,
            "noncollinear",
        ),
        (
            json!([[1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 0, 0]]),
            false,
            "closed=false",
        ),
    ] {
        rejected(
            &mut c,
            json!([{"op":"spatial_curve","input":{"name":"Guard","curve":{"kind":"control_spline","points_mm":points,"closed":closed}}}]),
            why,
        );
    }
}

fn planar_spline_job() -> Value {
    serde_json::from_str(include_str!("../examples/planar_splines.json")).unwrap()
}

fn shared_control_job() -> Value {
    // Intentionally not in native enumeration order. The two splines
    // reference the same endpoint, with distinct adjacent vertices.
    json!({"steps":[{"op":"constrained_sketch","input":{
        "name":"SharedCap","plane":"XY","network":{
            "points_mm":[[4,2],[6,0],[1,2],[2,2],[0,0],[5,2]],
            "control_splines":[[5,3,4,1],[1,6,2]],
            "constraints":[{"kind":"tangent_ends","curves":[
                {"kind":"control_spline","index":1},{"kind":"control_spline","index":2}
            ]}]
        }
    }}]})
}

#[test]
fn reordered_control_joint_keeps_six_vertices() {
    let mut c = Client::new();
    let mut net = shared_control_job()["steps"][0]["input"]["network"].clone();
    let report = c.ok("sketch_dof", net.clone());
    assert_eq!(report["degrees_of_freedom"], 11);
    assert_eq!(report["contacts"][0]["shared_point"], 1);
    assert_eq!(report["contacts"][0]["point_mm"], json!([4., 2.]));
    net["points_mm"][5][1] = json!(3.);
    assert_eq!(c.call("sketch_dof", net)["result"]["isError"], true);
}

fn scenario_shared_control_joint(c: &mut Client) {
    let result = c.ok("build_model", shared_control_job());
    let data = c.ok(
        "inspect_freedom",
        json!({
            "document_id":result["document"]["document_id"],"sketch":"SharedCap"
        }),
    );
    let network = &data["network"];
    assert_eq!(network["points_mm"].as_array().unwrap().len(), 6);
    assert_eq!(network["lines"], json!([]));
    let controls = &network["control_splines"];
    assert_eq!(controls.as_array().unwrap().len(), 2);
    let joint = &controls[0][3];
    assert!(joint.is_u64());
    assert_eq!(&controls[1][0], joint);
    assert_eq!(data["analysis"]["degrees_of_freedom"], 11);
    assert_eq!(&data["analysis"]["contacts"][0]["shared_point"], joint);
    assert_eq!(data["analysis"]["contacts"][0]["point_mm"], json!([4., 2.]));
}

fn scenario_planar_splines(c: &mut Client) {
    let built = c.ok("build_model", planar_spline_job());
    let doc = &built["document"]["document_id"];
    let steps = &built["result"]["steps"];
    let req = |name: &str| json!({"document_id":doc,"sketch":name});
    let info = |c: &mut Client, name: &str, kind: &str| {
        let data = c.ok(
            "sketch_info",
            json!({"document_id":doc,"sketch":name,"kind":kind}),
        );
        assert_eq!(data["total"], 1, "{data}");
        let item = data["items"][0].clone();
        assert!(item["length_mm"].as_f64().unwrap() > 0.);
        assert_eq!(item["closed"], item["spline_geometry"]["closed"]);
        assert_eq!(item["vertices_truncated"], false);
        item
    };
    let cap = c.ok("inspect_freedom", req("SplineCap"));
    assert_eq!(cap["analysis"]["degrees_of_freedom"], 0, "{cap}");
    assert_eq!(cap["analysis"]["contacts"].as_array().unwrap().len(), 2);
    assert_eq!(cap["network"]["lines"].as_array().unwrap().len(), 3);
    assert_eq!(cap["network"]["points_mm"].as_array().unwrap().len(), 6);
    assert_eq!(cap["native_constraint_status"], 51713);
    let top = info(c, "SplineCap", "control_spline");
    assert_eq!(top["closed"], false);
    assert_eq!(top["vertex_count"], 4);
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":doc}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let before = volume(c);
    let set = |c: &mut Client, par: &Value, value: f64| {
        c.ok("set_length",json!({"document_id":doc,"name":par["name"],"expected_expression":par["expression"],"value_mm":value}));
    };
    let height = &steps[0]["dimensions"][2];
    assert_eq!(height["name"], "CapSize_3");
    set(c, height, 12.);
    assert!((volume(c) - before - 480.).abs() < 0.05);
    let after = info(c, "SplineCap", "control_spline");
    assert!(
        (after["length_mm"].as_f64().unwrap() - top["length_mm"].as_f64().unwrap()).abs() < 1e-5
    );
    let fit = info(c, "FitGuide2D", "spline");
    assert_eq!(fit["method"], "smooth");
    assert!(
        fit["vertices"]
            .as_array()
            .unwrap()
            .iter()
            .all(|p| p["handle_active"] == false)
    );
    let guide = req("FitGuide2D");
    let free = c.ok("inspect_freedom", guide.clone());
    assert_eq!(free["analysis"]["degrees_of_freedom"], 7, "{free}");
    assert_eq!(
        free["network"]["fit_splines"][0]["points"][3],
        free["network"]["lines"][0][0]
    );
    assert_eq!(free["native_fit_bindings"].as_array().unwrap().len(), 4);
    let chord = &steps[2]["dimensions"][0];
    assert_eq!(chord["name"], "FitChord_1");
    set(c, chord, 22.);
    let mut finish = guide.clone();
    finish["fingerprint"] = free["fingerprint"].clone();
    assert_eq!(
        c.call("complete_freedom", finish.clone())["result"]["isError"],
        true
    );
    let preview = c.ok("inspect_freedom", guide.clone());
    assert_eq!(preview["can_complete"], true, "{preview}");
    assert!(
        (preview["analysis"]["fit_spline_mobile"][0]["chords"][0]["mm"]
            .as_f64()
            .unwrap()
            - 22.)
            .abs()
            < 1e-5
    );
    finish["fingerprint"] = preview["fingerprint"].clone();
    c.ok("complete_freedom", finish);
    let done = c.ok("inspect_freedom", guide);
    assert_eq!(done["analysis"]["degrees_of_freedom"], 0);
    assert_eq!(done["native_constraint_status"], 51713);
    let loops = c.ok("inspect_freedom", req("NestedSplines"));
    assert_eq!(loops["analysis"]["degrees_of_freedom"], 0);
    assert_eq!(loops["network"]["lines"], json!([]));
    assert_eq!(loops["network"]["points_mm"].as_array().unwrap().len(), 9);
    assert_eq!(loops["native_constraint_status"], 51713);
    for (group, kind, count, construction) in [
        ("control_splines", "control_spline", 5, false),
        ("fit_splines", "spline", 4, true),
    ] {
        assert_eq!(
            loops["network"][group][0]["points"]
                .as_array()
                .unwrap()
                .len(),
            count
        );
        let geo = &loops["splines"][group][0];
        let item = info(c, "NestedSplines", kind);
        assert_eq!(item["closed"], true);
        assert_eq!(item["construction"], construction);
        assert_eq!(geo["closed"], true);
        assert!(geo["periodic"].is_boolean() && geo["endpoint_gap_mm"].as_f64().unwrap() <= 1e-5);
        assert!(
            (geo["length_mm"].as_f64().unwrap() - item["length_mm"].as_f64().unwrap()).abs() < 1e-5
        );
    }
}

#[test]
fn planar_spline_constraints_and_chords() {
    let mut c = Client::new();
    let job = planar_spline_job();
    for (step, dof) in [(0, 0), (2, 7), (3, 0)] {
        let mut net = job["steps"][step]["input"]["network"].clone();
        let report = c.ok("sketch_dof", net.clone());
        assert_eq!(report["degrees_of_freedom"], dof, "{report}");
        assert_eq!(report["dependent_constraints"], json!([]));
        assert_eq!(report["remaining_after_suggestions"], 0);
        if step == 0 {
            assert_eq!(report["contacts"][0]["shared_point"], 1);
            assert_eq!(report["contacts"][1]["shared_point"], 4);
            assert_eq!(report["spline_mobile"][0]["control_polygon_mm"], 80.);
            assert_eq!(
                report["spline_mobile"][0]["start_direction"],
                json!([0., 1.])
            );
            assert_eq!(
                report["spline_mobile"][0]["end_direction"],
                json!([0., -1.])
            );
            assert_eq!(report["dimensions"][2]["value"], 10.);
        } else if step == 2 {
            let f = &report["fit_spline_mobile"][0];
            assert_eq!(f["method"], "smooth");
            assert_eq!(f["chords"][0]["mm"], 20.);
            assert_eq!(f["chords"][0]["length_mobile"], false);
            assert_eq!(f["chords"][0]["direction_mobile"], true);
            net["constraints"]
                .as_array_mut()
                .unwrap()
                .extend(report["suggestions"].as_array().unwrap().clone());
            let full = c.ok("sketch_dof", net);
            assert_eq!(full["degrees_of_freedom"], 0);
            assert_eq!(full["dependent_constraints"], json!([]));
        } else {
            assert_eq!(
                report["spline_mobile"][0]["polygon_edges"][4]["points"],
                json!([5, 1])
            );
            assert!(report["spline_mobile"][0]["start_direction"].is_null());
            assert_eq!(report["fit_spline_mobile"][0]["construction"], true);
            assert_eq!(
                report["fit_spline_mobile"][0]["chords"][3]["points"],
                json!([9, 6])
            );
        }
    }
}

#[test]
fn planar_spline_tangent_pairs() {
    let mut c = Client::new();
    for (kind, id, intrinsic) in [("arc", 1, 1), ("ellipse", 1, 2), ("control_spline", 2, 0)] {
        let mut net = json!({"points_mm":[[0,0],[0,3],[5,0],[5,-8],[11,-9],[5,6],[13,7]],
            "control_splines":[[3,4,5]],"constraints":[{"kind":"tangent_ends",
            "curves":[{"kind":"control_spline","index":1},{"kind":kind,"index":id}]}]});
        match kind {
            "arc" => {
                net["points_mm"][1] = json!([0, 5]);
                net["arcs"] = json!([{"center":1,"start":3,"end":2}]);
            }
            "ellipse" => {
                net["ellipses"] = json!([{"center":1,"major_radius_mm":5,"minor_radius_mm":3,"arc":{"start":3,"end":2}}])
            }
            _ => net["control_splines"] = json!([[3, 4, 5], [7, 6, 3]]),
        }
        for _ in 0..2 {
            let r = c.ok("sketch_dof", net.clone());
            assert_eq!(r["intrinsic_rank"], intrinsic);
            assert_eq!(r["rank"], intrinsic + 1);
            assert_eq!(r["contacts"][0]["shared_point"], 3);
            assert_eq!(r["contacts"][0]["relation"], "control_spline");
            net["constraints"][0]["curves"]
                .as_array_mut()
                .unwrap()
                .reverse();
        }
        net["points_mm"][3] = json!([5.2, -8]);
        assert_eq!(c.call("sketch_dof", net)["result"]["isError"], true);
    }
}

#[test]
fn planar_spline_guards() {
    let mut c = Client::new();
    let base = planar_spline_job()["steps"][0].clone();
    for (controls, fits, why) in [
        (
            json!([{"points":[1,2,3,4],"closed":true}]),
            json!([]),
            "no endpoint",
        ),
        (
            json!([[1, 2, 3, 4], [4, 3, 2, 1]]),
            json!([]),
            "Duplicate control",
        ),
        (json!([[0, 2, 3, 4]]), json!([]), "Invalid index"),
        (
            json!([[1, 2, 3, 4]]),
            json!([{"points":[1,2,1]}]),
            "Repeated fit",
        ),
        (
            json!([]),
            json!([{"points":[1,2,6],"closed":true}]),
            "noncollinear",
        ),
        (
            json!([]),
            json!([{"points":[1,3,5],"closed":true},{"points":[3,5,1],"closed":true}]),
            "Duplicate fit",
        ),
        (json!([[1, 2, 3, 4]]), json!([{"points":[3]}]), "2 to 64"),
    ] {
        let mut s = base.clone();
        s["input"]["network"]["control_splines"] = controls;
        s["input"]["network"]["fit_splines"] = fits;
        rejected(&mut c, json!([s]), why);
    }
    let mut guide = planar_spline_job()["steps"][2].clone();
    guide["input"]["network"]["constraints"] =
        json!([{"kind":"ground_fit_spline","spline":1},{"kind":"ground","point":2}]);
    rejected(&mut c, json!([guide]), "Dependent");
}

fn conic_job() -> Value {
    serde_json::from_str(include_str!("../examples/tangent_conics.json")).unwrap()
}

#[test]
fn nonshared_conic_contacts() {
    let mut c = Client::new();
    for (step, relation, point, dof) in [
        (0, "external", [20., 0.], 0),
        (2, "internal", [20., 0.], 0),
        (3, "external", [0., 12.], 11),
    ] {
        let mut net = conic_job()["steps"][step]["input"]["network"].clone();
        for _ in 0..2 {
            let r = c.ok("sketch_dof", net.clone());
            assert_eq!(r["degrees_of_freedom"], dof, "{r}");
            assert_eq!(r["dependent_constraints"], json!([]));
            assert_eq!(r["remaining_after_suggestions"], 0);
            let joint = &r["contacts"][0];
            assert!(joint["shared_point"].is_null());
            assert_eq!(joint["relation"], relation);
            for (k, v) in point.iter().enumerate() {
                assert!((joint["point_mm"][k].as_f64().unwrap() - v).abs() < 1e-8);
            }
            let mut full = net.clone();
            full["constraints"]
                .as_array_mut()
                .unwrap()
                .extend(r["suggestions"].as_array().unwrap().clone());
            let done = c.ok("sketch_dof", full);
            assert_eq!(done["degrees_of_freedom"], 0);
            assert_eq!(done["dependent_constraints"], json!([]));
            net["constraints"]
                .as_array_mut()
                .unwrap()
                .iter_mut()
                .find(|r| r["kind"] == "tangent_conics")
                .unwrap()["curves"]
                .as_array_mut()
                .unwrap()
                .reverse();
        }
    }
}
#[test]
fn conic_contact_guards() {
    let mut c = Client::new();
    let mut job = conic_job()["steps"][0].clone();
    for (x, r, why) in [
        (25.001, 5., "No isolated"),
        (24.99, 5., "No isolated"),
        (0., 12., "Ambiguous"),
        (12.8, 7.2, "Singular"),
    ] {
        let net = &mut job["input"]["network"];
        net["points_mm"][1] = json!([x, 0]);
        net["circles"][0]["radius_mm"] = json!(r);
        net["constraints"] = json!([{"kind":"tangent_conics","curves":[{"kind":"circle","index":1},{"kind":"ellipse","index":1}]}]);
        // A common center is represented by one shared point.
        if x == 0. {
            net["circles"][0]["center"] = json!(1);
            net["points_mm"] = json!([[0, 0]]);
        }
        rejected(&mut c, json!([job]), why);
        job = conic_job()["steps"][0].clone();
    }
    for kind in ["ellipses", "arcs"] {
        let mut arc = conic_job()["steps"][3].clone();
        let spec = &mut arc["input"]["network"][kind][0];
        if kind == "ellipses" {
            spec["arc"]["counterclockwise"] = json!(false);
        } else {
            spec["counterclockwise"] = json!(false);
        }
        rejected(&mut c, json!([arc]), "No isolated");
    }
    let base = conic_job()["steps"][0].clone();
    for (kind, id, why) in [
        ("ellipse", 1, "distinct"),
        ("ellipse", 2, "Invalid index"),
        ("arc", 0, "Invalid index"),
    ] {
        let mut temp = base.clone();
        temp["input"]["network"]["constraints"][3]["curves"][1] = json!({"kind":kind,"index":id});
        rejected(&mut c, json!([temp]), why);
    }
}

#[test]
fn conic_shared_endpoint_rank() {
    let mut c = Client::new();
    let mut net = json!({"points_mm":[[0,0],[0,16],[20,0],[0,12],[4,16]],
        "ellipses":[{"center":1,"major_radius_mm":20,"minor_radius_mm":12,"arc":{"start":3,"end":4}}],
        "arcs":[{"center":2,"start":4,"end":5}],
        "constraints":[{"kind":"tangent_conics","curves":[{"kind":"arc","index":1},{"kind":"ellipse","index":1}]}]});
    let a = c.ok("sketch_dof", net.clone());
    assert_eq!(a["contacts"][0]["shared_point"], 4);
    assert_eq!(a["rank"], 4);
    net["constraints"][0]["kind"] = json!("tangent_ends");
    assert_eq!(c.ok("sketch_dof", net), a);
}

fn scenario_conic_tangency(c: &mut Client) {
    let built = c.ok("build_model", conic_job());
    let doc = &built["document"]["document_id"];
    let dims = &built["result"]["steps"][0]["dimensions"];
    let inspect = |c: &mut Client, name: &str| {
        c.ok("inspect_freedom", json!({"document_id":doc,"sketch":name}))
    };
    for (name, relation, point) in [
        ("InnerContact", "internal", [20., 0.]),
        ("ArcContact", "external", [0., 12.]),
    ] {
        let read = inspect(c, name);
        let contact = &read["analysis"]["contacts"][0];
        assert_eq!(contact["relation"], relation, "{read}");
        assert!(contact["shared_point"].is_null());
        for (j, q) in point.iter().enumerate() {
            assert!((contact["point_mm"][j].as_f64().unwrap() - q).abs() < 1e-5);
        }
    }
    for (idx, major, radius) in [
        (None, 20., 5.),
        (Some(0_usize), 22., 5.),
        (Some(2), 22., 6.),
    ] {
        if let Some(i) = idx {
            let param = &dims[i];
            assert_eq!(param["name"], format!("Roller_{}", i + 1));
            let target = if i == 0 { major } else { radius };
            c.ok("set_length",json!({"document_id":doc,"name":param["name"],"expected_expression":param["expression"],"value_mm":target}));
        }
        let read = inspect(c, "RollerLayout");
        assert_eq!(read["analysis"]["degrees_of_freedom"], 0);
        let joint = &read["analysis"]["contacts"][0];
        assert_eq!(joint["relation"], "external");
        assert!((joint["point_mm"][0].as_f64().unwrap() - major).abs() < 1e-5);
        assert!(joint["point_mm"][1].as_f64().unwrap().abs() < 1e-5);
        let mass = c.ok("mass_properties", json!({"document_id":doc}));
        assert!((mass["center_mm"][0].as_f64().unwrap() - major - radius).abs() < 1e-5);
        assert!(
            (mass["volume_mm3"].as_f64().unwrap() - 8. * std::f64::consts::PI * radius * radius)
                .abs()
                < 0.01
        );
    }
}

fn oval_job() -> Value {
    serde_json::from_str(include_str!("../examples/mirrored_ovals.json")).unwrap()
}

#[test]
fn ellipse_alignment_completion() {
    let mut c = Client::new();
    for (step, vars, intrinsic, remaining) in [(0, 15, 0, 0), (2, 14, 0, 10), (3, 34, 6, 16)] {
        let mut net = oval_job()["steps"][step]["input"]["network"].clone();
        let r = c.ok("sketch_dof", net.clone());
        assert_eq!(r["variables"], vars);
        assert_eq!(r["intrinsic_rank"], intrinsic);
        assert_eq!(r["degrees_of_freedom"], remaining, "{r}");
        assert_eq!(r["dependent_constraints"], json!([]));
        assert_eq!(r["remaining_after_suggestions"], 0);
        let rel = &r["alignments"];
        match step {
            0 => {
                assert_eq!(rel[0]["rule"]["kind"], "symmetric_ellipses");
                assert_eq!(rel[0]["centers"], json!([3, 4]));
                assert_eq!(r["dimensions"][3]["value"], 10.);
                assert_eq!(r["dimensions"][5]["value"], 30.);
            }
            2 => {
                assert_eq!(rel[0]["shared_center"], false);
                assert_eq!(rel[1]["center_distance_mm"], 24.);
                assert_eq!(rel[1]["rule"]["major"], json!([true, false]));
            }
            _ => {
                assert_eq!(rel[0]["endpoint_pairs"], json!([[5, 8], [6, 7]]));
                assert_eq!(rel[1]["endpoint_pairs"], json!([[11, 13], [12, 14]]));
            }
        }
        net["constraints"]
            .as_array_mut()
            .unwrap()
            .extend(r["suggestions"].as_array().unwrap().clone());
        let done = c.ok("sketch_dof", net);
        assert_eq!(done["degrees_of_freedom"], 0);
        assert_eq!(done["dependent_constraints"], json!([]));
    }
}

#[test]
fn alignment_shared_geometry() {
    let mut c = Client::new();
    let mut net = json!({"points_mm":[[0,0],[12,0]],"lines":[[1,2]],
        "ellipses":[{"center":1,"major_radius_mm":8,"minor_radius_mm":4},
            {"center":1,"major_radius_mm":5,"minor_radius_mm":2,"rotation_deg":90}],
        "constraints":[{"kind":"ellipse_collinear","ellipse":2,"major":false,"line":1},
            {"kind":"collinear_ellipse_axes","ellipses":[2,1],"major":[false,true]}]});
    let r = c.ok("sketch_dof", net.clone());
    assert_eq!(r["rank"], 2);
    assert_eq!(r["dependent_constraints"], json!([]));
    assert_eq!(r["alignments"][0]["shared_center"], true);
    assert_eq!(r["alignments"][1]["shared_center"], true);
    net["constraints"]
        .as_array_mut()
        .unwrap()
        .push(json!({"kind":"ellipse_parallel","ellipse":1,"major":true,"line":1}));
    assert_eq!(c.ok("sketch_dof", net)["dependent_constraints"], json!([3]));
    // Sharing one endpoint on the mirror line removes one independent equation.
    let mut arcs = json!({"points_mm":[[0,-8],[0,8],[-3,0],[3,0],[0,4],[-8,0],[8,0]],
        "lines":[[1,2]],"arcs":[{"center":3,"start":5,"end":6},{"center":4,"start":7,"end":5}],
        "constraints":[{"kind":"symmetric_arcs","arcs":[1,2],"axis":1}]});
    let r = c.ok("sketch_dof", arcs.clone());
    assert_eq!(
        r["alignments"][0]["endpoint_pairs"],
        json!([[5, 5], [6, 7]])
    );
    assert_eq!(r["rank"], 6, "{r}");
    assert_eq!(r["dependent_constraints"], json!([]));
    arcs["constraints"]
        .as_array_mut()
        .unwrap()
        .push(json!({"kind":"on_line","point":5,"line":1}));
    assert_eq!(
        c.ok("sketch_dof", arcs)["dependent_constraints"],
        json!([2])
    );
}

#[test]
fn alignment_rejections() {
    let mut c = Client::new();
    let job = oval_job();
    for (step, key, value, why) in [
        (
            0,
            "/ellipses/1/rotation_deg",
            json!(30),
            "axes do not match",
        ),
        (
            0,
            "/ellipses/1/minor_radius_mm",
            json!(6),
            "equal corresponding radii",
        ),
        (0, "/points_mm/3/0", json!(17.9), "reflected points"),
        (
            0,
            "/constraints/9/ellipses",
            json!([1, 1]),
            "distinct ellipses",
        ),
        (0, "/constraints/9/axis", json!(0), "Invalid index"),
        (2, "/points_mm/3/1", json!(0.01), "parallel but offset"),
        (2, "/points_mm/2/1", json!(0.01), "center does not lie"),
        (
            2,
            "/constraints/1/major",
            json!([true, true]),
            "axes do not satisfy",
        ),
        (3, "/arcs/1/counterclockwise", json!(true), "sweeps differ"),
        (3, "/ellipses/1/arc", json!(null), "two full ellipses"),
        (
            3,
            "/ellipses/1/arc",
            json!({"start":8,"end":7}),
            "sweeps differ",
        ),
        (
            3,
            "/arcs/1",
            json!({"center":10,"start":14,"end":13,"counterclockwise":false}),
            "sweeps differ",
        ),
    ] {
        let mut item = job["steps"][step].clone();
        *item["input"]["network"].pointer_mut(key).unwrap() = value;
        rejected(&mut c, json!([item]), why);
    }
    // Swapping the endpoint IDs of a semicircle keeps |sweep| unchanged.
    let mut arcs = json!({"points_mm":[[0,-9],[0,9],[-5,0],[5,0],[-8,0],[-2,0],[2,0],[8,0]],
        "lines":[[1,2]],"arcs":[{"center":3,"start":5,"end":6},{"center":4,"start":7,"end":8}],
        "constraints":[{"kind":"symmetric_arcs","arcs":[1,2],"axis":1}]});
    assert_eq!(c.ok("sketch_dof", arcs.clone())["rank"], 7);
    arcs["arcs"][1]["counterclockwise"] = json!(false);
    assert_eq!(c.call("sketch_dof", arcs)["result"]["isError"], true);
}

fn scenario_mirrored_ovals(c: &mut Client) {
    let built = c.ok("build_model", oval_job());
    let doc = &built["document"]["document_id"];
    let dims = &built["result"]["steps"][0]["dimensions"];
    let inspect = |c: &mut Client, name: &str| {
        c.ok("inspect_freedom", json!({"document_id":doc,"sketch":name}))
    };
    let axes = inspect(c, "AlignedAxes");
    let relations = axes["analysis"]["alignments"].as_array().unwrap();
    assert_eq!(relations.len(), 2);
    let pair = relations
        .iter()
        .find(|r| r["rule"]["kind"] == "collinear_ellipse_axes")
        .unwrap();
    assert!((pair["center_distance_mm"].as_f64().unwrap() - 24.).abs() < 1e-6);
    for i in 0..2 {
        let id = pair["rule"]["ellipses"][i].as_u64().unwrap() as usize;
        let major = axes["network"]["ellipses"][id - 1]["major_radius_mm"]
            .as_f64()
            .unwrap();
        assert_eq!(pair["rule"]["major"][i], (major - 8.).abs() < 1e-6);
    }
    assert_eq!(axes["analysis"]["degrees_of_freedom"], 10);
    let trimmed = inspect(c, "ReflectedArcs");
    assert_eq!(trimmed["analysis"]["degrees_of_freedom"], 16);
    let pairs = trimmed["analysis"]["alignments"].as_array().unwrap();
    assert_eq!(pairs.len(), 2);
    for pair in pairs {
        for ends in pair["endpoint_pairs"].as_array().unwrap() {
            let point = |k: usize, j: usize| {
                trimmed["network"]["points_mm"][ends[k].as_u64().unwrap() as usize - 1][j]
                    .as_f64()
                    .unwrap()
            };
            assert!((point(0, 0) + point(1, 0)).abs() < 1e-5);
            assert!((point(0, 1) - point(1, 1)).abs() < 1e-5);
        }
    }
    let mut previous = Value::Null;
    for (major, angle) in [(10., 30.), (12., 45.)] {
        if major > 10. {
            assert_eq!(dims[3]["name"], "WindowDim_4");
            assert_eq!(dims[5]["name"], "WindowDim_6");
            c.ok("set_expressions",json!({"document_id":doc,"edits":[
                {"name":"WindowDim_4","expected_expression":dims[3]["expression"],"expression":"12 mm"},
                {"name":"WindowDim_6","expected_expression":dims[5]["expression"],"expression":"45 deg"}]}));
        }
        let read = inspect(c, "OvalWindows");
        assert_ne!(previous, read["fingerprint"]);
        previous = read["fingerprint"].clone();
        assert_eq!(read["analysis"]["degrees_of_freedom"], 0);
        assert_eq!(
            read["analysis"]["alignments"][0]["rule"]["kind"],
            "symmetric_ellipses"
        );
        let ellipses = read["network"]["ellipses"].as_array().unwrap();
        assert_eq!(ellipses.len(), 2);
        for e in ellipses {
            let center = &read["network"]["points_mm"][e["center"].as_u64().unwrap() as usize - 1];
            let x = center[0].as_f64().unwrap();
            let dir = if x < 0. { angle } else { 180. - angle };
            assert!((x.abs() - 18.).abs() < 1e-5 && center[1].as_f64().unwrap().abs() < 1e-5);
            assert!((e["rotation_deg"].as_f64().unwrap() - dir).abs() < 1e-5);
            assert!((e["major_radius_mm"].as_f64().unwrap() - major).abs() < 1e-5);
            assert!((e["minor_radius_mm"].as_f64().unwrap() - 5.).abs() < 1e-5);
        }
        let mass = c.ok("mass_properties", json!({"document_id":doc}));
        let volume = 6. * std::f64::consts::PI * (42. * 42. - 2. * major * 5.);
        assert!((mass["volume_mm3"].as_f64().unwrap() - volume).abs() < 0.1);
        assert!(mass["center_mm"][0].as_f64().unwrap().abs() < 1e-5);
    }
}

#[test]
#[ignore = "Requires 2023 Apprentice and nested IPT fixtures"]
fn support_holes_and_concavities() {
    let Some(base) = std::env::var_os("INVENTOR_TEST_NESTED") else {
        return;
    };
    let folder = std::path::Path::new(&base).join("3d_printer_part");
    let mut c = Client::new();
    let source = |name: &str| json!({"path":folder.join(format!("{name}.ipt"))});
    for (file, id, face, edge, width, inner) in [
        ("x-carriage-holder", 3, 7, 1, 2.5, true),
        ("x-end-motor", 5, 8, 21, 1.197, true),
        ("Y-idler", 15, 4, 9, 16.94427191, false),
        ("Y-idler", 17, 4, 3, 19.05572809, false),
    ] {
        let r = c.ok(
            "fillet_screen",
            json!({"source":source(file),"body":1,"edges":[id],"radius_mm":width}),
        );
        assert_eq!(r["screen_complete"], true, "{r}");
        let s = r["analyzed"][0]["supports"]
            .as_array()
            .unwrap()
            .iter()
            .find(|v| v["face"] == face)
            .unwrap();
        assert_eq!(s["inner_boundary"], inner);
        assert_eq!(s["boundary_edge"], edge);
        assert!((s["width_mm"].as_f64().unwrap() - width).abs() < 1e-6);
        let b=c.ok("blend_screen",json!({"source":source(file),"blend":{"name":"Taper","body":1,"shape":{"kind":"round","groups":[{"kind":"variable","edges":[id],"start_mm":0.1,"end_mm":0.2,"stations":[{"edge":id,"fraction":0.6,"radius_mm":width+0.1}]}]}}}));
        assert_eq!(b["unsupported_strips"], json!([]));
        assert_eq!(b["support_risk_edges"], json!([id]));
        let side = b["edges"][0]["supports"]
            .as_array()
            .unwrap()
            .iter()
            .find(|v| v["face"] == face)
            .unwrap();
        assert!((side["clearance_range_mm"][0].as_f64().unwrap() + 0.1).abs() < 1e-6);
    }
    for (r, risk) in [(1.349, false), (1.35, true), (1.351, true)] {
        let q = c.ok(
            "fillet_screen",
            json!({"source":source("x-carriage"),"body":1,"edges":[65,63],"radius_mm":r}),
        );
        assert!((q["group_limit_mm"].as_f64().unwrap() - 1.35).abs() < 1e-6);
        assert_eq!(
            q["conflicting_edges"].as_array().unwrap().len(),
            if risk { 2 } else { 0 }
        );
        for e in q["analyzed"].as_array().unwrap() {
            let support = e["supports"]
                .as_array()
                .unwrap()
                .iter()
                .find(|s| s["face"] == 16)
                .unwrap();
            assert_eq!(support["first_peer_contact"]["parallel"], true);
            assert_eq!(
                support["first_peer_contact"]["edge"],
                128 - e["edge"].as_i64().unwrap()
            );
        }
    }
}
#[test]
#[ignore = "Requires 2023 Apprentice and Web samples"]
fn individual_corner_setbacks() {
    let mut c = Client::new();
    let mut q = json!({"source":web_source("my_part1.ipt"),"blend":{"body":1,"name":"Test","shape":{"kind":"round","groups":[{"kind":"constant","radius_mm":2,"edges":(1..=12).collect::<Vec<_>>()}]}}});
    let r = c.ok("blend_screen", q.clone());
    let mut edge_ids = vec![];
    for e in r["edges"].as_array().unwrap() {
        let id = &e["edge"];
        let v = &e["vertices"];
        q["blend"]["shape"]["setbacks"] = json!([{"vertex":v[0],"distance_mm":2,"overrides":[{"edge":id,"distance_mm":33}]},{"vertex":v[1],"distance_mm":3,"overrides":[{"edge":id,"distance_mm":18}]}]);
        let b = c.ok("blend_screen", q.clone());
        assert_eq!(b["setback_overrun_edges"], json!([id]));
        let item = &b["edges"][id.as_u64().unwrap() as usize - 1];
        assert_eq!(item["setbacks_by_end_mm"], json!([33., 18.]));
        assert!((item["remaining_length_mm"].as_f64().unwrap() + 0.2).abs() < 1e-7);
        edge_ids.push(id);
    }
    let a = &r["corners"][0];
    let wrong = edge_ids
        .into_iter()
        .find(|id| !a["selected_edges"].as_array().unwrap().contains(id))
        .unwrap();
    q["blend"]["shape"]["setbacks"] = json!([{"vertex":a["vertex"],"distance_mm":1,"overrides":[{"edge":wrong,"distance_mm":8}]}]);
    let bad = c.call("blend_screen", q);
    assert!(
        bad["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("does not meet vertex"),
        "{bad}"
    );
}
#[test]
fn override_guards() {
    let mut c = Client::new();
    let steps = |overrides: Value| json!([{"op":"blend","input":{"name":"Corner","body":1,"shape":{"kind":"round","groups":[{"kind":"constant","radius_mm":1,"edges":[1,2,3]}],"setbacks":[{"vertex":1,"distance_mm":3,"overrides":overrides}]}}}]);
    let r=c.ok("validate_model",json!({"document_id":"existing","steps":steps(json!([{"edge":1,"distance_mm":4},{"edge":2,"distance_mm":5}]))}));
    assert_eq!(r["valid"], true);
    for (items, reason) in [
        (
            json!([{"edge":1,"distance_mm":1},{"edge":1,"distance_mm":2}]),
            "Duplicate index",
        ),
        (json!([{"edge":4,"distance_mm":4}]), "explicitly selected"),
        (json!([{"edge":2,"distance_mm":0}]), "Dimensions must"),
        (json!([]), "Expected 1-512"),
    ] {
        let bad = c.call(
            "validate_model",
            json!({"document_id":"existing","steps":steps(items)}),
        );
        assert!(
            bad["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains(reason),
            "{bad}"
        );
    }
}

fn control_knots_recipe() -> Value {
    serde_json::from_str(include_str!("../examples/control_knots.json")).unwrap()
}
#[test]
fn control_knot_plan_and_recipe() {
    let mut c = Client::new();
    let source = json!({"planar":{"order":4,"poles_mm":[[0,0],[0,20],[40,20],[40,0]],"knots":[2,2,2,2,6,6,6,6]}});
    let preview = c.ok(
        "control_knot_plan",
        json!({"source":source,"fractions":[0.75,0.5,0.25,0.5]}),
    );
    assert_eq!(preview["insertions"][0]["parameter"], 5.);
    assert_eq!(preview["insertions"][1]["point_mm"], json!([20., 15.]));
    assert_eq!(preview["insertions"][3]["multiplicity_after"], 2);
    assert_eq!(preview["change"]["pole_count_after"], 8);
    assert!(
        preview["change"]["max_sample_displacement_mm"]
            .as_f64()
            .unwrap()
            < 1e-8
    );
    for f in [
        vec![],
        vec![0.],
        vec![1.],
        vec![1.01],
        vec![-0.4],
        vec![0.5; 4],
        vec![0.5; 33],
    ] {
        assert_eq!(
            c.call("control_knot_plan", json!({"source":source,"fractions":f}))["result"]["isError"],
            true
        );
    }
    let periodic = json!({"spatial":{"order":3,"periodic":true,"poles_mm":[[2,3,1],[6,1,2],[8,7,5],[3,5,8],[2,4,4]],"weights":[1,2,1,3,2]}});
    let p = c.ok(
        "control_knot_plan",
        json!({"source":periodic,"fractions":[0.97,0.02]}),
    );
    assert_eq!(p["result"]["spatial"]["periodic"], true);
    assert_eq!(p["change"]["pole_count_after"], 7);
    assert!(p["after"]["seam_gap_mm"].as_f64().unwrap() < 1e-7);
    let job = control_knots_recipe();
    for i in 0..5 {
        let mut bad = job.clone();
        match i {
            0 => bad["steps"][3]["input"]["index"] = json!(2),
            1 => bad["steps"][4]["input"]["index"] = json!(0),
            2 => bad["steps"][3]["input"]["spatial"] = json!(true),
            3 => bad["steps"][3]["input"]["fractions"] = json!([0.]),
            _ => bad["steps"][4]["input"]["fractions"] = json!(vec![0.1; 33]),
        }
        assert_eq!(c.call("validate_model", bad)["result"]["isError"], true);
    }
    let mut ext = json!({"document_id":"part","steps":[job["steps"][4]]});
    assert_eq!(
        c.call("validate_model", ext.clone())["result"]["isError"],
        true
    );
    ext["steps"][0]["input"]["fingerprint"] = json!("xx");
    assert_eq!(
        c.call("validate_model", ext.clone())["result"]["isError"],
        true
    );
    ext["steps"][0]["input"]["fingerprint"] = json!("b".repeat(64));
    assert_eq!(c.ok("validate_model", ext)["valid"], true);
    let points = (0..255).map(|i| json!([i, i % 3])).collect::<Vec<_>>();
    let mut over = json!({"steps":[{"op":"sketch","input":{"name":"KnotCap","plane":"XY","entities":[{"kind":"control_spline","points":points}]}},job["steps"][3]]});
    assert_eq!(
        c.call("validate_model", over.clone())["result"]["isError"],
        true
    );
    over["steps"][1]["input"]["fractions"] = json!([0.44]);
    assert_eq!(c.ok("validate_model", over)["valid"], true);
}

fn scenario_control_knots(c: &mut Client) {
    let recipe = control_knots_recipe();
    let steps = recipe["steps"].as_array().unwrap();
    let part = c.ok("build_model", json!({"steps":&steps[..3]}));
    let id = &part["document"]["document_id"];
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":id}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let initial = volume(c);
    assert!(initial > 2400.);
    for step in &steps[3..] {
        let mut edit = step["input"].clone();
        let q =
            json!({"document_id":id,"index":1,"sketch":edit["sketch"],"spatial":edit["spatial"]});
        let before = c.ok("inspect_control_spline", q.clone());
        assert_eq!(before["can_insert"], true, "{before}");
        let predicted = c.ok(
            "control_knot_plan",
            json!({"source":before["source"],"fractions":edit["fractions"]}),
        );
        edit["fingerprint"] = before["fingerprint"].clone();
        let trial = c.ok(
            "probe_control_knots",
            json!({"document_id":id,"geometry_version":before["geometry_version"],"edit":edit}),
        );
        assert_eq!(trial["rollback_verified"], true);
        assert_eq!(trial["fits"], true, "{trial}");
        assert_eq!(
            c.ok("inspect_control_spline", q.clone())["fingerprint"],
            before["fingerprint"]
        );
        assert!((volume(c) - initial).abs() < 0.01);
        let args = json!({"document_id":id,"input":edit});
        let done = c.ok("insert_control_knots", args.clone());
        let result = &done["result"]["steps"][0];
        assert_eq!(result["stages"].as_array().unwrap().len(), 2);
        assert_eq!(result["dimensions_preserved"], before["dimensions"]);
        if edit["spatial"] == false {
            assert_eq!(result["dimensions_preserved"], 2);
            assert!(result["protected_points_preserved"].as_i64().unwrap() >= 2);
        }
        let after = c.ok("inspect_control_spline", q.clone());
        assert_eq!(
            after["control_count"].as_i64().unwrap(),
            before["control_count"].as_i64().unwrap() + 2
        );
        assert_eq!(after["reference_hash"], before["reference_hash"]);
        assert_eq!(after["endpoint_keys"], before["endpoint_keys"]);
        assert_eq!(after["constraints_hash"], before["constraints_hash"]);
        assert!(
            (after["length_mm"].as_f64().unwrap()
                - predicted["after"]["length_mm"].as_f64().unwrap())
            .abs()
                < 0.001
        );
        let stale = c.call("insert_control_knots", args);
        assert!(
            stale["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains("Stale control spline fingerprint")
        );
        assert_eq!(
            c.ok("inspect_control_spline", q)["fingerprint"],
            after["fingerprint"]
        );
        assert!((volume(c) - initial).abs() < 0.01);
    }
}

fn fit_split_recipe() -> Value {
    serde_json::from_str(include_str!("../examples/fit_split.json")).unwrap()
}
#[test]
fn fit_split_plan_and_recipe() {
    let mut c = Client::new();
    let job = fit_split_recipe();
    assert_eq!(c.ok("validate_model", job.clone())["steps"], 5);
    for i in 0..2 {
        let net = &job["steps"][i]["input"]["network"];
        let input = &job["steps"][i + 2]["input"];
        let mut q = json!({"source":{"points_mm":net["points_mm"],"spatial":input["spatial"],"method":net["fit_splines"][0]["method"]},"division":input["division"]});
        let data = c.ok("fit_split_plan", q.clone());
        assert_eq!(data["within_limits"], true, "{data}");
        assert_eq!(data["joins"].as_array().unwrap().len(), 1 - i);
        assert_eq!(data["pieces"].as_array().unwrap().len(), 2 + i);
        assert_eq!(data["removed_original_mm"].as_f64().unwrap() > 0., i == 1);
        q["division"]["max_deviation_mm"] = json!(1e-7);
        assert_eq!(c.ok("fit_split_plan", q.clone())["within_limits"], false);
        q["source"]["points_mm"][1] = net["points_mm"][0].clone();
        assert_eq!(c.call("fit_split_plan", q)["result"]["isError"], true);
    }
    for bad in [
        json!({"cuts":[]}),
        json!({"cuts":[1]}),
        json!({"cuts":[5]}),
        json!({"cuts":[3,2]}),
        json!({"cuts":[2,2]}),
        json!({"keep":[]}),
        json!({"keep":[3]}),
        json!({"keep":[1,1]}),
        json!({"max_turn_deg":181}),
        json!({"max_deviation_mm":0}),
    ] {
        let mut test = job.clone();
        test["steps"][2]["input"]["division"]
            .as_object_mut()
            .unwrap()
            .extend(bad.as_object().unwrap().clone());
        assert_eq!(
            c.call("validate_model", test)["result"]["isError"],
            true,
            "{bad}"
        );
    }
    // Apprentice 2023 can generate a three-point Acad segment that
    // misses its middle fit point, even for a generous split tolerance.
    let acad = json!({"source":{"spatial":false,"points_mm":job["steps"][0]["input"]["network"]["points_mm"],"method":"acad"},"division":{"cuts":[3],"max_deviation_mm":2}});
    let rejected = c.call("fit_split_plan", acad);
    assert!(
        rejected["result"]["content"][0]["text"]
            .as_str()
            .unwrap()
            .contains("fit point 2")
    );
    let op = &job["steps"][2];
    let mut ext = json!({"document_id":"part","steps":[op]});
    assert_eq!(
        c.call("validate_model", ext.clone())["result"]["isError"],
        true
    );
    ext["steps"][0]["input"]["fingerprint"] = json!("b".repeat(64));
    assert_eq!(c.ok("validate_model", ext)["valid"], true);
    let repeated = json!({"steps":[job["steps"][0],op,op]});
    assert_eq!(
        c.call("validate_model", repeated)["result"]["isError"],
        true
    );
}

fn fit_loop_recipe() -> Value {
    serde_json::from_str(include_str!("../examples/fit_loops.json")).unwrap()
}
fn scenario_fit_split(c: &mut Client) {
    for job in [fit_split_recipe(), fit_loop_recipe()] {
        scenario_fit_recipe(c, job);
    }
}
fn scenario_fit_recipe(c: &mut Client, job: Value) {
    let steps = job["steps"].as_array().unwrap();
    let part = c.ok("build_model", json!({"steps":&steps[..2]}));
    let id = &part["document"]["document_id"];
    for step in &steps[2..4] {
        let mut edit = step["input"].clone();
        let q =
            json!({"document_id":id,"sketch":edit["sketch"],"spatial":edit["spatial"],"index":1});
        let before = c.ok("inspect_fit_spline", q.clone());
        assert_eq!(before["can_split"], true, "{before}");
        assert_eq!(before["source"]["closed"], edit["closed"] == true);
        if edit["closed"] == true {
            let mut wrong = edit.clone();
            wrong["closed"] = json!(false);
            wrong["fingerprint"] = before["fingerprint"].clone();
            let invalid = c.ok("probe_fit_split", json!({"document_id":id,"edit":wrong}));
            assert_eq!(invalid["fits"], false);
            assert_eq!(invalid["rollback_verified"], true);
        }
        let plan = c.ok(
            "fit_split_plan",
            json!({"source":before["source"],"division":edit["division"]}),
        );
        assert_eq!(plan["within_limits"], true);
        edit["fingerprint"] = before["fingerprint"].clone();
        let trial = c.ok(
            "probe_fit_split",
            json!({"document_id":id,"geometry_version":before["geometry_version"],"edit":edit}),
        );
        assert_eq!(trial["fits"], true, "{trial}");
        assert_eq!(trial["rollback_verified"], true);
        let mut tight = edit.clone();
        tight["division"]["max_deviation_mm"] = json!(1e-7);
        let reject = c.ok("probe_fit_split", json!({"document_id":id,"edit":tight}));
        assert_eq!(reject["trial"]["analysis"]["within_limits"], false);
        assert_eq!(reject["rollback_verified"], true);
        assert_eq!(
            c.call("split_fit_spline", json!({"document_id":id,"input":tight}))["result"]["isError"],
            true
        );
        assert_eq!(
            c.ok("inspect_fit_spline", q.clone())["fingerprint"],
            before["fingerprint"]
        );
        let args =
            json!({"document_id":id,"geometry_version":before["geometry_version"],"input":edit});
        let done = c.ok("split_fit_spline", args);
        let result = &done["result"]["steps"][0];
        assert_eq!(result["dimensions_preserved"], 1);
        assert_eq!(result["retained"].as_array().unwrap().len(), 2);
        let after = c.ok("inspect_fit_spline", q.clone());
        assert_eq!(after["construction"], true);
        assert_eq!(after["reference_hash"], before["reference_hash"]);
        assert_eq!(after["fit_point_keys"], before["fit_point_keys"]);
        for child in result["retained"].as_array().unwrap() {
            let mut req = q.clone();
            req["index"] = child["index"].clone();
            let read = c.ok("inspect_fit_spline", req);
            let i = child["piece"].as_u64().unwrap() as usize - 1;
            let sequence = &plan["pieces"][i]["point_indices"];
            let keys = sequence
                .as_array()
                .unwrap()
                .iter()
                .map(|v| &before["fit_point_keys"][v.as_u64().unwrap() as usize - 1])
                .collect::<Vec<_>>();
            assert_eq!(read["source"]["closed"], false);
            assert_eq!(read["fit_point_keys"], json!(keys));
            assert_eq!(read["fit_point_keys"], child["fit_point_keys"]);
        }
        let stale = c.call("split_fit_spline", json!({"document_id":id,"input":edit}));
        assert!(
            stale["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains("Stale fit spline fingerprint")
        );
    }
    c.ok("build_model", json!({"document_id":id,"steps":[steps[4]]}));
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":id}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let first = volume(c);
    assert!(first > 500.);
    let dim = &part["result"]["steps"][0]["dimensions"][0];
    c.ok("set_length",json!({"document_id":id,"name":dim["name"],"expected_expression":dim["expression"],"value_mm":41}));
    assert!((first - volume(c)).abs() > 0.01);
}

#[test]
fn closed_fit_split_plan_and_recipe() {
    let mut c = Client::new();
    let job = fit_loop_recipe();
    assert_eq!(c.ok("validate_model", job.clone())["steps"], 5);
    for i in 0..2 {
        let net = &job["steps"][i]["input"]["network"];
        let edit = &job["steps"][i + 2]["input"];
        let mut q = json!({"source":{"spatial":edit["spatial"],"points_mm":net["points_mm"],"closed":true,"method":net["fit_splines"][0]["method"]},"division":edit["division"]});
        let out = c.ok("fit_split_plan", q.clone());
        assert_eq!(out["within_limits"], true, "{out}");
        assert_eq!(out["original"]["closed"], true);
        assert_eq!(
            out["original"]["fit_fractions"].as_array().unwrap().len(),
            9 + i
        );
        assert_eq!(out["pieces"][1 + i]["crosses_seam"], true);
        assert_eq!(
            out["pieces"][1 + i]["point_indices"],
            if i == 0 {
                json!([6, 7, 8, 1, 2])
            } else {
                json!([8, 9, 1, 2])
            }
        );
        assert_eq!(out["joins"].as_array().unwrap().len(), 2 - i);
        assert_eq!(out["joins"][1 - i]["fit_point"], 2);
        assert_eq!(out["joins"][1 - i]["pieces"], json!([2 + i, 1]));
        q["division"]["max_turn_deg"] = json!(0.);
        assert_eq!(c.ok("fit_split_plan", q)["within_limits"], false);
    }
    for (key, invalid) in [
        ("cuts", json!([1])),
        ("cuts", json!([1, 9])),
        ("keep", json!([3])),
        ("cuts", json!([4, 4])),
    ] {
        let mut test = job.clone();
        test["steps"][2]["input"]["division"][key] = invalid;
        assert_eq!(c.call("validate_model", test)["result"]["isError"], true);
    }
    let mut mismatch = job.clone();
    mismatch["steps"][2]["input"]["closed"] = json!(false);
    assert_eq!(
        c.call("validate_model", mismatch)["result"]["isError"],
        true
    );
    let op = &job["steps"][2];
    let mut child = op.clone();
    child["input"]["index"] = json!(3);
    child["input"]["division"]["cuts"] = json!([3]);
    let mut steps = json!({"steps":[job["steps"][0],op,child]});
    assert_eq!(
        c.call("validate_model", steps.clone())["result"]["isError"],
        true
    );
    steps["steps"][2]["input"]["closed"] = json!(false);
    assert_eq!(c.ok("validate_model", steps)["valid"], true);
}

fn fit_station_recipe() -> Value {
    serde_json::from_str(include_str!("../examples/fit_stations.json")).unwrap()
}
#[test]
fn fit_stations_previews_and_guards() {
    let mut c = Client::new();
    let job = fit_station_recipe();
    assert_eq!(c.ok("validate_model", job.clone())["steps"], 7);
    for i in 0..2 {
        let net = &job["steps"][i]["input"]["network"];
        let edit = &job["steps"][i + 2]["input"];
        let mut source = json!({"spatial":edit["spatial"],"closed":i==1,"points_mm":net["points_mm"],"method":net["fit_splines"][0]["method"]});
        let out = c.ok(
            "fit_insert_plan",
            json!({"source":source,"insertion":edit["insertion"]}),
        );
        assert_eq!(out["within_limits"], true, "{out}");
        let expansion = &out["expanded"];
        if i == 0 {
            assert_eq!(
                expansion["source_indices"],
                json!([1, 2, null, null, 3, 4, null, 5])
            );
            assert_eq!(expansion["stations"][0]["input_index"], 3);
            assert!((expansion["stations"][2]["distance_mm"].as_f64().unwrap() - 6.).abs() < 1e-5);
        } else {
            assert_eq!(expansion["stations"][0]["index"], 10);
            assert_eq!(out["result"]["closed"], true);
        }
        source["points_mm"] = expansion["points_mm"].clone();
        let division = &job["steps"][i + 4]["input"]["division"];
        let split = c.ok(
            "fit_split_plan",
            json!({"source":source,"division":division}),
        );
        assert_eq!(split["within_limits"], true, "{split}");
        assert_eq!(split["joins"].as_array().unwrap().len(), 1);
        assert_eq!(split["pieces"].as_array().unwrap().len(), 2 + i);
        assert_eq!(split["pieces"][i + 1]["crosses_seam"], i == 1);
    }
    let src = json!({"spatial":false,"points_mm":[[0,0],[30,0]],"method":"smooth"});
    let split=c.ok("fit_split_plan",json!({"source":src,"division":{"stations":[{"after":1,"distance_mm":12}],"max_deviation_mm":1e-5}}));
    assert_eq!(split["within_limits"], true);
    assert!((split["pieces"][0]["original_length_mm"].as_f64().unwrap() - 12.).abs() < 1e-5);
    for bad in [
        json!([]),
        json!([{"after":0,"distance_mm":1}]),
        json!([{"after":2,"distance_mm":1}]),
        json!([{"after":1,"length_fraction":1}]),
        json!([{"after":1,"distance_mm":30}]),
        json!([{"after":1,"parameter_fraction":0.5,"length_fraction":0.5}]),
        json!([{"after":1,"length_fraction":0.5},{"after":1,"distance_mm":15}]),
        json!(vec![json!({"after":1,"distance_mm":10}); 33]),
    ] {
        let r = c.call(
            "fit_insert_plan",
            json!({"source":src,"insertion":{"stations":bad,"max_deviation_mm":1.}}),
        );
        assert!(
            r["result"]["isError"] == true || r.get("error").is_some(),
            "{r}"
        );
    }
    let steps = &job["steps"];
    for invalid in [
        json!({"steps":[steps[0],steps[4]]}),
        json!({"document_id":"ID","steps":[steps[2]]}),
        json!({"steps":[steps[1],steps[5]]}),
        json!({"steps":[steps[0],steps[2],steps[4],steps[2]]}),
    ] {
        assert_eq!(c.call("validate_model", invalid)["result"]["isError"], true);
    }
}

fn scenario_fit_stations(c: &mut Client) {
    let job = fit_station_recipe();
    let steps = job["steps"].as_array().unwrap();
    let part = c.ok("build_model", json!({"steps":&steps[..2]}));
    let id = &part["document"]["document_id"];
    for step in &steps[2..6] {
        let mut edit = step["input"].clone();
        let inserting = step["op"] == "insert_fit_points";
        let q =
            json!({"document_id":id,"index":1,"sketch":edit["sketch"],"spatial":edit["spatial"]});
        let snapshot = c.ok("inspect_fit_spline", q.clone());
        edit["fingerprint"] = snapshot["fingerprint"].clone();
        let probe = if inserting {
            "probe_fit_insert"
        } else {
            "probe_fit_split"
        };
        let commit = step["op"].as_str().unwrap();
        let trial = c.ok(
            probe,
            json!({"document_id":id,"geometry_version":snapshot["geometry_version"],"edit":edit}),
        );
        assert_eq!(trial["rollback_verified"], true);
        assert_eq!(trial["fits"], true, "{trial}");
        assert_eq!(
            c.ok("inspect_fit_spline", q.clone())["fingerprint"],
            snapshot["fingerprint"]
        );
        let mut strict = edit.clone();
        strict[if inserting { "insertion" } else { "division" }]["max_deviation_mm"] = json!(1e-7);
        let fail = c.ok(probe, json!({"document_id":id,"edit":strict}));
        assert_eq!(fail["trial"]["analysis"]["within_limits"], false);
        assert_eq!(
            c.call(commit, json!({"document_id":id,"input":strict}))["result"]["isError"],
            true
        );
        assert_eq!(
            c.ok("inspect_fit_spline", q.clone())["fingerprint"],
            snapshot["fingerprint"]
        );
        let done = c.ok(
            commit,
            json!({"document_id":id,"geometry_version":snapshot["geometry_version"],"input":edit}),
        );
        let result = &done["result"]["steps"][0];
        let after = c.ok("inspect_fit_spline", q);
        assert_eq!(after["construction"], !inserting);
        assert_eq!(after["reference_hash"], snapshot["reference_hash"]);
        assert_eq!(result["dimensions_preserved"], 1);
        let expanded = &result["analysis"]["expanded"];
        if inserting {
            for (i, entry) in expanded["source_indices"]
                .as_array()
                .unwrap()
                .iter()
                .enumerate()
            {
                if let Some(k) = entry.as_u64() {
                    assert_eq!(
                        after["fit_point_keys"][i],
                        snapshot["fit_point_keys"][k as usize - 1]
                    );
                }
            }
            assert_eq!(after["fit_point_keys"], result["fit_point_keys"]);
        } else {
            let links = result["attached_stations"].as_array().unwrap();
            assert_eq!(links.len(), expanded["stations"].as_array().unwrap().len());
            for link in links {
                let idx = link["index"].as_u64().unwrap() as usize;
                let mut found = false;
                for child in result["retained"].as_array().unwrap() {
                    let piece = &result["analysis"]["pieces"]
                        [child["piece"].as_u64().unwrap() as usize - 1];
                    if let Some(pos) = piece["point_indices"]
                        .as_array()
                        .unwrap()
                        .iter()
                        .position(|v| *v == idx)
                    {
                        found = true;
                        assert_eq!(child["fit_point_keys"][pos], link["point_key"]);
                    }
                }
                assert!(found);
            }
        }
        let stale = c.call(commit, json!({"document_id":id,"input":edit}));
        assert!(
            stale["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains("Stale fit spline fingerprint")
        );
    }
    c.ok("build_model", json!({"document_id":id,"steps":[steps[6]]}));
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":id}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let initial = volume(c);
    assert!(initial > 500.);
    let dim = &part["result"]["steps"][0]["dimensions"][0];
    c.ok("set_length",json!({"document_id":id,"name":dim["name"],"expected_expression":dim["expression"],"value_mm":41}));
    assert!((initial - volume(c)).abs() > 0.01);
}

fn fit_handles_recipe() -> Value {
    serde_json::from_str(include_str!("../examples/fit_handles.json")).unwrap()
}
#[test]
fn fit_handles_previews_and_guards() {
    let mut c = Client::new();
    let job = fit_handles_recipe();
    assert_eq!(c.ok("validate_model", job.clone())["steps"], 7);
    let steps = &job["steps"];
    for i in 0..2 {
        let net = &steps[i]["input"]["network"];
        let mut src = json!({"spatial":i==1,"points_mm":net["points_mm"],"method":net["fit_splines"][0]["method"]});
        let mut change = steps[i + 2]["input"]["change"].clone();
        let out = c.ok("fit_handle_plan", json!({"source":src,"change":change}));
        assert_eq!(out["within_limits"], true, "{out}");
        assert!(out["deviation_lower_mm"].as_f64().unwrap() > 0.01);
        let result = &out["result"];
        assert_eq!(result["handles"][0]["point"], 3);
        assert!(result["tangent_check"]["max_error_deg"].as_f64().unwrap() < 0.01);
        change["max_deviation_mm"] = json!(1e-7);
        assert_eq!(
            c.ok("fit_handle_plan", json!({"source":src,"change":change}))["within_limits"],
            false
        );
        src["handles"] = result["handles"].clone();
        let next = c.ok(
            "fit_handle_plan",
            json!({"source":src,"change":steps[i+4]["input"]["change"]}),
        );
        assert_eq!(next["within_limits"], true);
        if i == 0 {
            assert_eq!(next["result"]["handles"][0]["weight"], 1.1);
            assert!(next["deviation_lower_mm"].as_f64().unwrap() > 0.001);
        } else {
            assert_eq!(next["result"]["handles"], json!([]));
            assert_eq!(next["result"]["basis"], out["original"]["basis"]);
        }
        let insert=c.ok("fit_insert_plan",json!({"source":src,"insertion":{"stations":[{"after":1,"length_fraction":0.3}],"max_deviation_mm":20}}));
        assert_eq!(insert["result"]["handles"][0]["point"], 4);
        let split = c.ok(
            "fit_split_plan",
            json!({"source":src,"division":{"cuts":[3],"max_deviation_mm":20}}),
        );
        assert_eq!(split["pieces"][0]["result"]["handles"][0]["point"], 3);
        assert_eq!(split["pieces"][1]["result"]["handles"][0]["point"], 1);
        assert!(split["max_turn_deg"].as_f64().unwrap() < 0.02);
    }
    let src = json!({"spatial":false,"points_mm":[[0,0],[5,5],[10,0]]});
    for changes in [
        json!([]),
        json!([{"point":2}]),
        json!([{"point":2,"weight":1}]),
        json!([{"point":2,"disable":true}]),
        json!([{"point":1,"tangent":[0,0]}]),
        json!([{"point":1,"tangent":[1,0,0]}]),
        json!([{"point":2,"disable":true,"tangent":[1,0]}]),
        json!([{"point":2,"tangent":[1,0],"weight":0}]),
        json!([{"point":0,"tangent":[1,0]}]),
        json!([{"point":4,"tangent":[1,0]}]),
        json!([{"point":2,"tangent":[1,0]},{"point":2,"weight":2}]),
    ] {
        let r = c.call(
            "fit_handle_plan",
            json!({"source":src,"change":{"changes":changes,"max_deviation_mm":3}}),
        );
        assert_eq!(r["result"]["isError"], true, "{r}");
    }
    let mut bad = steps[2].clone();
    bad["input"]["change"]["changes"][0]["point"] = json!(6);
    for job in [
        json!({"steps":[steps[0],bad]}),
        json!({"document_id":"ID","steps":[steps[2]]}),
    ] {
        assert_eq!(c.call("validate_model", job)["result"]["isError"], true)
    }
}

#[test]
fn spatial_handle_length_previews_use_measured_spans_and_keep_legacy_weights() {
    let mut c = Client::new();
    let src = json!({"spatial":true,"method":"sweet",
        "points_mm":[[2,2,4],[11,7,8],[21,9,11],[30,7,14]],
        "handles":[{"point":2,"tangent":[4,2,1],"weight":1}]});
    let base = 6.597249482762421;
    let q = json!({"source":src,"handle_lengths_mm":[{"point":2,"length_mm":base}],
        "change":{"changes":[{"point":2,"length_mm":8,"add_reference":true}],"max_deviation_mm":3}});
    let p = c.ok("fit_handle_plan", q.clone());
    assert_eq!(p["within_limits"], true);
    assert!(p["length_scope"].is_string());
    assert_eq!(p["length_targets"][0]["add_reference"], true);
    assert_eq!(p["length_targets"][0]["before_mm"], base);
    let w = 8. / base;
    assert!((p["result"]["handles"][0]["weight"].as_f64().unwrap() - w).abs() < 1e-12);
    let measured = c.ok(
        "fit_handle_plan",
        json!({"source":src,"change":{"changes":[{"point":2,"weight":w}],"max_deviation_mm":3}}),
    );
    assert_eq!(p["result"], measured["result"]);
    assert!(measured.get("length_targets").is_none());
    for (field, value) in [
        ("handle_lengths_mm", json!(null)),
        ("handle_lengths_mm", json!([])),
        ("handle_lengths_mm", json!([{"point":2,"length_mm":0}])),
        ("handle_lengths_mm", json!([{"point":3,"length_mm":2}])),
        (
            "handle_lengths_mm",
            json!([{"point":2,"length_mm":5},{"point":2,"length_mm":5}]),
        ),
        (
            "source",
            json!({"spatial":false,"points_mm":[[0,0],[5,5],[9,1]],"handles":[{"point":2,"tangent":[1,1]}]}),
        ),
        (
            "change",
            json!({"changes":[{"point":2,"length_mm":8,"weight":2}],"max_deviation_mm":2}),
        ),
        (
            "change",
            json!({"changes":[{"point":2,"length_mm":8,"disable":true}],"max_deviation_mm":2}),
        ),
        (
            "change",
            json!({"changes":[{"point":2,"weight":1,"add_reference":true}],"max_deviation_mm":2}),
        ),
    ] {
        let mut bad = q.clone();
        bad[field] = value;
        assert_eq!(c.call("fit_handle_plan", bad)["result"]["isError"], true);
    }
    let edit = json!({"op":"edit_fit_handles","input":{"sketch":"HandleDatum","index":1,"spatial":true,
        "fingerprint":"b".repeat(64),"change":q["change"]}});
    let job = json!({"document_id":"part","steps":[edit]});
    assert_eq!(c.ok("validate_model", job.clone())["steps"], 1);
    let mut wrong = job;
    wrong["steps"][0]["input"]["spatial"] = json!(false);
    assert_eq!(c.call("validate_model", wrong)["result"]["isError"], true);
}

fn scenario_fit_handles(c: &mut Client) {
    let job = fit_handles_recipe();
    let steps = job["steps"].as_array().unwrap();
    let part = c.ok("build_model", json!({"steps":&steps[..2]}));
    let id = &part["document"]["document_id"];
    for step in &steps[2..6] {
        let mut edit = step["input"].clone();
        let q =
            json!({"document_id":id,"sketch":edit["sketch"],"index":1,"spatial":edit["spatial"]});
        let before = c.ok("inspect_fit_spline", q.clone());
        edit["fingerprint"] = before["fingerprint"].clone();
        let trial = c.ok(
            "probe_fit_handles",
            json!({"document_id":id,"geometry_version":before["geometry_version"],"edit":edit}),
        );
        assert_eq!(trial["rollback_verified"], true);
        assert_eq!(trial["fits"], true, "{trial}");
        assert_eq!(c.ok("inspect_fit_spline", q.clone()), before);
        let mut strict = edit.clone();
        strict["change"]["max_deviation_mm"] = json!(1e-7);
        assert_eq!(
            c.call("edit_fit_handles", json!({"document_id":id,"input":strict}))["result"]["isError"],
            true
        );
        assert_eq!(c.ok("inspect_fit_spline", q.clone()), before);
        let ok = c.ok("edit_fit_handles", json!({"document_id":id,"input":edit}));
        let after = c.ok("inspect_fit_spline", q);
        for key in [
            "reference_hash",
            "fit_point_keys",
            "constraints_hash",
            "dimensions",
        ] {
            assert_eq!(before[key], after[key]);
        }
        let result = &ok["result"]["steps"][0]["analysis"]["result"];
        assert_eq!(result, &after["geometry"]);
        assert_eq!(after["source"]["handles"], result["handles"]);
        assert_ne!(after["fingerprint"], before["fingerprint"]);
        assert_eq!(
            c.call("edit_fit_handles", json!({"document_id":id,"input":edit}))["result"]["isError"],
            true
        );
    }
    c.ok("build_model", json!({"document_id":id,"steps":[steps[6]]}));
    assert!(
        c.ok("mass_properties", json!({"document_id":id}))["volume_mm3"]
            .as_f64()
            .unwrap()
            > 500.
    );
}

fn handle_dimensions_job() -> Value {
    serde_json::from_str(include_str!("../examples/handle_dimensions.json")).unwrap()
}

#[test]
fn fit_handle_angle_and_length_remove_independent_degrees_of_freedom() {
    let mut c = Client::new();
    let job = handle_dimensions_job();
    let valid = c.ok("validate_model", job.clone());
    assert_eq!(valid["valid"], true);
    assert_eq!(valid["steps"], 2);
    let source = &job["steps"][0]["input"]["network"];
    let rules = source["constraints"].as_array().unwrap();
    for (angle, length) in [(false, false), (true, false), (false, true), (true, true)] {
        let mut net = source.clone();
        let mut selected = rules[..5].to_vec();
        if angle {
            selected.push(rules[5].clone());
        }
        if length {
            selected.push(rules[6].clone());
        }
        net["constraints"] = Value::Array(selected);
        let r = c.ok("sketch_dof", net);
        let count = usize::from(angle) + usize::from(length);
        assert_eq!(r["variables"], 12);
        assert_eq!(r["rank"], 10 + count, "{r}");
        assert_eq!(r["degrees_of_freedom"], 2 - count, "{r}");
        assert_eq!(r["dependent_constraints"], json!([]));
        let h = &r["fit_spline_mobile"][0]["handles"][0];
        assert_eq!(h["point"], 3);
        assert_eq!(h["direction_mobile"], !angle);
        assert_eq!(h["weight_mobile"], !length);
        let dims = r["dimensions"].as_array().unwrap();
        assert_eq!(dims.len(), count);
        if angle {
            assert_eq!(dims[0]["constraint"], 6);
            assert_eq!(dims[0]["rule"]["kind"], "fit_handle_angle");
            assert_eq!(dims[0]["unit"], "deg");
            assert!((dims[0]["value"].as_f64().unwrap() - 10.).abs() < 1e-8);
        }
        if length {
            let size = &dims[usize::from(angle)];
            assert_eq!(size["constraint"], 5 + count);
            assert_eq!(size["rule"], rules[6]);
            assert_eq!(size["unit"], "mm");
            // Inventor measures the physical span between native handle endpoints.
            assert_eq!(size.get("value"), Some(&Value::Null));
        }
    }
}

#[test]
fn fit_handle_angle_quadrants_keep_the_same_rank_and_length() {
    let mut c = Client::new();
    let mut job = handle_dimensions_job();
    for (reverse, degrees) in [
        ([false, false], 10.),
        ([true, false], 170.),
        ([false, true], 170.),
        ([true, true], 10.),
    ] {
        let net = &mut job["steps"][0]["input"]["network"];
        net["constraints"][5]["reverse"] = json!(reverse);
        let r = c.ok("sketch_dof", net.clone());
        let angle = &r["dimensions"][0];
        assert_eq!(angle["rule"]["reverse"], json!(reverse));
        assert!((angle["value"].as_f64().unwrap() - degrees).abs() < 1e-8);
        assert_eq!(r["degrees_of_freedom"], 0);
        assert_eq!(r["dimensions"][1].get("value"), Some(&Value::Null));
        assert_eq!(c.ok("validate_model", job.clone())["valid"], true);
    }
    // A supplementary angle is another measurement of the same rotation.
    let net = &mut job["steps"][0]["input"]["network"];
    let mut other = net["constraints"][5].clone();
    other["reverse"] = json!([false, true]);
    net["constraints"].as_array_mut().unwrap().push(other);
    let r = c.ok("sketch_dof", net.clone());
    assert_eq!(r["dependent_constraints"], json!([8]));
    assert_eq!(c.call("validate_model", job)["result"]["isError"], true);
}

#[test]
fn fit_handle_dimensions_reject_invalid_axes_and_inactive_fit_slots() {
    let mut c = Client::new();
    let mut job = handle_dimensions_job();
    let net = &mut job["steps"][0]["input"]["network"];
    net["lines"] = json!([[1, 5], [1, 2]]);
    net["constraints"][5]["reverse"] = json!([false, false]);
    assert_eq!(c.ok("sketch_dof", net.clone())["degrees_of_freedom"], 0);
    assert_eq!(c.ok("validate_model", job.clone())["valid"], true);
    for (path, replacement) in [
        // The angle can use the baseline. The span needs every fit point fixed.
        ("/constraints/1", json!({"kind":"distance","points":[1,2]})),
        ("/constraints/5/axes/0/line", json!(0)),
        ("/constraints/5/axes/1/point", json!(2)),
        ("/constraints/6/point", json!(4)),
        ("/constraints/6/spline", json!(2)),
        ("/constraints/5/reverse", json!([true])),
        ("/fit_splines/0/handles/0/tangent", json!([1, 0])),
        ("/fit_splines/0/handles/0/tangent", json!([-1, 0])),
        (
            "/constraints/5/axes/0",
            json!({"kind":"handle","spline":1,"point":3}),
        ),
        ("/constraints/5/axes/1", json!({"kind":"line","line":2})),
    ] {
        let mut bad = job.clone();
        let net = &mut bad["steps"][0]["input"]["network"];
        *net.pointer_mut(path).unwrap() = replacement;
        let r = c.call("sketch_dof", net.clone());
        assert_eq!(r["result"]["isError"], true, "{path}: {r}");
        let r = c.call("validate_model", bad);
        assert_eq!(r["result"]["isError"], true, "{path}: {r}");
    }
}

fn handle_freedom_job() -> Value {
    serde_json::from_str(include_str!("../examples/handle_freedom.json")).unwrap()
}
#[test]
fn handle_freedom_relations_and_completion() {
    let mut c = Client::new();
    let job = handle_freedom_job();
    assert_eq!(c.ok("validate_model", job.clone())["steps"], 4);
    for (i, dof, left) in [(0, 10, 1), (1, 7, 1), (2, 15, 0)] {
        let mut net = job["steps"][i]["input"]["network"].clone();
        let tool = if i == 0 { "sketch_dof" } else { "spatial_dof" };
        let r = c.ok(tool, net.clone());
        assert_eq!(r["degrees_of_freedom"], dof, "{r}");
        assert_eq!(r["remaining_after_suggestions"], left, "{r}");
        let h = &r["fit_spline_mobile"][usize::from(i == 1)]["handles"][0];
        assert_eq!(h["direction_mobile"], i == 2);
        assert_eq!(h["weight_mobile"], true);
        if i == 2 {
            assert_eq!(r["suggestions"][0]["kind"], "ground_fit_handle");
            assert_eq!(r["suggestions"][1], json!({"kind":"ground","point":2}));
            let mut handle_only = net.clone();
            handle_only["constraints"] = json!([r["suggestions"][0]]);
            assert_eq!(c.ok(tool, handle_only)["degrees_of_freedom"], 12);
            net["constraints"] = json!([]);
        }
        net["constraints"]
            .as_array_mut()
            .unwrap()
            .extend(r["suggestions"].as_array().unwrap().iter().cloned());
        let check = c.ok(tool, net);
        assert_eq!(check["degrees_of_freedom"], left);
        assert_eq!(check["dependent_constraints"], json!([]));
        let mut step = job["steps"][i].clone();
        step["input"]["auto_complete"] = json!(true);
        let build = json!({"steps":[step]});
        if i == 2 {
            assert_eq!(c.ok("validate_model", build)["valid"], true)
        } else {
            assert_eq!(c.call("validate_model", build)["result"]["isError"], true)
        }
    }
    let net = &job["steps"][0]["input"]["network"];
    for handles in [
        json!([]),
        json!([{"point":3,"tangent":[1,1]}]),
        json!([{"point":3,"tangent":[1,0,0]}]),
        json!([{"point":3,"tangent":[1,0],"weight":0}]),
        json!([{"point":3,"tangent":[1,0]},{"point":3,"tangent":[1,0]}]),
    ] {
        let mut bad = net.clone();
        bad["fit_splines"][0]["handles"] = handles;
        assert_eq!(c.call("sketch_dof", bad)["result"]["isError"], true);
    }
}
fn scenario_handle_freedom(c: &mut Client) {
    let part = c.ok("build_model", handle_freedom_job());
    let id = &part["document"]["document_id"];
    let arch = c.ok(
        "inspect_freedom",
        json!({"document_id":id,"sketch":"ArchHandle"}),
    );
    let rail = c.ok(
        "inspect_spatial_freedom",
        json!({"document_id":id,"path":"HandleJunction"}),
    );
    for (r, i) in [(&arch, 0), (&rail, 1)] {
        assert_eq!(r["network"]["points_mm"].as_array().unwrap().len(), 5);
        assert_eq!(r["network"]["lines"].as_array().unwrap().len(), 1 - i);
        let h = &r["analysis"]["fit_spline_mobile"][i]["handles"][0];
        assert_eq!(h["direction_dof"], 0);
        assert_eq!(h["weight_mobile"], true);
        assert_eq!(r["can_complete"], false);
    }
    let q = json!({"document_id":id,"path":"HandleDatum"});
    let before = c.ok("inspect_spatial_freedom", q.clone());
    assert_eq!(before["can_complete"], true, "{before}");
    let commit = json!({"document_id":id,"path":"HandleDatum","fingerprint":before["fingerprint"]});
    c.ok("complete_spatial_freedom", commit.clone());
    let after = c.ok("inspect_spatial_freedom", q);
    assert_eq!(after["analysis"]["degrees_of_freedom"], 0);
    assert_eq!(
        after["analysis"]["fit_spline_mobile"][0]["handles"][0]["weight_mobile"],
        false
    );
    assert_eq!(
        c.call("complete_spatial_freedom", commit)["result"]["isError"],
        true
    );
    assert!(
        c.ok("mass_properties", json!({"document_id":id}))["volume_mm3"]
            .as_f64()
            .unwrap()
            > 500.
    );
}

fn driven_sector_job() -> Value {
    serde_json::from_str(include_str!("../examples/driven_sector.json")).unwrap()
}
#[test]
fn driven_sector_preview_and_guards() {
    let mut c = Client::new();
    let job = driven_sector_job();
    assert_eq!(c.ok("validate_model", job.clone())["steps"], 2);
    let input = &job["steps"][0]["input"];
    let q = json!({"origin_mm":[0,0,0],"axis_direction":[2,0,0],"reference_normal":[0,0,1],"direction":"positive",
        "angles_deg":input["angles_deg"],"loops_mm":input["section"]["loops_mm"]});
    let out = c.ok("sector_plan", q.clone());
    assert_eq!(out["profile"]["area_mm2"], 64.);
    assert_eq!(out["frame"]["start_deg"], -30.);
    assert_eq!(out["frame"]["sweep_deg"], 110.);
    assert!((out["swept_volume_mm3"].as_f64().unwrap() - 976. * 110f64.to_radians()).abs() < 1e-8);
    assert!((out["centroid_mm"][0].as_f64().unwrap() - 4.).abs() < 1e-10);
    for (k, v) in [
        ("axis_direction", json!([0, 0, 1])),
        ("direction", json!("symmetric")),
        ("angles_deg", json!([270, 90])),
        ("angles_deg", json!([30, -1])),
        ("loops_mm", json!([[[0, -2], [2, 0], [0, 1]]])),
    ] {
        let mut bad = q.clone();
        bad[k] = v;
        assert_eq!(c.call("sector_plan", bad)["result"]["isError"], true);
    }
    for (k, v) in [
        ("axis", json!("Z")),
        ("name", json!("Bad name")),
        ("operation", json!("surface")),
        ("direction", json!("symmetric")),
        ("angles_deg", json!([260, 100])),
        ("origin_point", json!("Missing")),
    ] {
        let mut bad = job.clone();
        bad["steps"][0]["input"][k] = v;
        assert_eq!(c.call("validate_model", bad)["result"]["isError"], true);
    }
    let mut linked = job;
    linked["steps"][1]["input"]["section"]["sketch"]["plane"] = json!("Sleeve_Start");
    let graph = c.ok("recipe_impact", json!({"recipe":linked,"step":1}));
    assert_eq!(graph["downstream_paths"], json!([[1, 2]]));
}
fn scenario_driven_sector(c: &mut Client) {
    let result = c.ok("build_model", driven_sector_job());
    let id = &result["document"]["document_id"];
    let steps = &result["result"]["steps"];
    for i in 0..2 {
        assert_eq!(steps[i]["native_two_directional"], false);
        assert_eq!(steps[i]["construction"], "rotated_start_plane");
    }
    let volume = |c: &mut Client| {
        c.ok("mass_properties", json!({"document_id":id}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let expected =
        |sweep: f64| 976. * sweep.to_radians() - 18. * std::f64::consts::PI * 35f64.to_radians();
    assert!((volume(c) - expected(110.)).abs() < 0.1);
    let src = json!({"kind":"active","document_id":id,"feature":"Sleeve"});
    let review = c.ok(
        "revolution_plan",
        json!({"source":src,"angles_deg":[45,60]}),
    );
    assert_eq!(review["editable"], true, "{review}");
    assert_eq!(review["source"]["drivers"]["start_plane"], "Sleeve_Start");
    assert_eq!(review["write_order"], json!(["primary", "opposite"]));
    let mut request = json!({"document_id":id,"geometry_version":review["source"]["geometry_version"],"edit":{"action":"revolution_angles","feature":"Sleeve","angles_deg":[45,61],"fingerprint":review["fingerprint"]}});
    assert_eq!(
        c.call("feature_history", request.clone())["result"]["isError"],
        true
    );
    assert!((volume(c) - expected(110.)).abs() < 0.1);
    request["edit"]["angles_deg"] = json!([45, 60]);
    c.ok("feature_history", request.clone());
    assert_eq!(
        c.call("feature_history", request)["result"]["isError"],
        true
    );
    assert!((volume(c) - expected(105.)).abs() < 0.1);
    let updated = c.ok(
        "revolution_plan",
        json!({"source":src,"angles_deg":[80,30]}),
    );
    assert!(
        (updated["source"]["drivers"]["frame"]["start_deg"]
            .as_f64()
            .unwrap()
            + 60.)
            .abs()
            < 1e-6
    );
}

#[test]
fn decal_and_mold_revision_preflight() {
    let mut c = Client::new();
    let job = |definition: Value| {
        json!({"document_id":"existing","steps":[
            {"op":"revise_feature","input":{"feature":"Target","definition":definition}}
        ]})
    };
    let ok = c.ok("validate_model",job(json!({"kind":"decal","replacement":{"source":"sketch","sketch":"Layout","image":2},"expected_image":"Old"})));
    assert_eq!(
        ok["existing_references"],
        json!(["feature Target", "sketch Layout"])
    );
    let ok = c.ok("validate_model",job(json!({"kind":"core_cavity","part_body":1,"workpiece_body":2,"runoff":[{"work_surface":1,"body":1}],"hole_patches":[{"work_surface":2,"body":1}],"inserts":[3],"pull":[0,0,-1],"tolerance_mm":0.001})));
    assert_eq!(ok["existing_references"], json!(["feature Target"]));
    for definition in [
        json!({"kind":"core_cavity"}),
        json!({"kind":"core_cavity","runoff":[]}),
        json!({"kind":"core_cavity","pull":[0,0,0]}),
        json!({"kind":"core_cavity","part_body":2,"workpiece_body":2}),
        json!({"kind":"core_cavity","inserts":[1,1]}),
        json!({"kind":"core_cavity","tolerance_mm":0}),
        json!({"kind":"core_cavity","runoff":[{"body":1}],"hole_patches":[{"body":1}]}),
        json!({"kind":"core_cavity","workpiece_body":1,"runoff":[{"body":1}]}),
        json!({"kind":"decal","replacement":{"source":"sketch","sketch":"A","image":0}}),
        json!({"kind":"decal","replacement":{"source":"sketch","sketch":"A","image":1,"width_mm":10}}),
        json!({"kind":"decal","replacement":{"source":"file","path":"relative.png"}}),
        json!({"kind":"decal","replacement":{"source":"file","path":"relative.png","at":[0,0],"width_mm":-1}}),
    ] {
        assert_eq!(
            c.call("validate_model", job(definition.clone()))["result"]["isError"],
            true,
            "{definition}"
        );
    }
}

#[test]
fn part_feature_inputs_and_dependencies() {
    let mut c = Client::new();
    let step = |op: &str, v: Value| json!({"document_id":"existing","steps":[{"op":op,"input":v}]});
    for (op, input, refs) in [
        (
            "bend_part",
            json!({"name":"B","sketch":"Axis","body":1,"line":1,"shape":{"kind":"arc_length_angle","arc_length_mm":6,"angle_deg":120},"side":"symmetric","normal":false}),
            json!(["sketch Axis"]),
        ),
        (
            "mark",
            json!({"name":"Logo","groups":[{"sketch":"Mark","text_boxes":[1,2]},{"sketch":"Mark","curves":[{"kind":"line","index":1}],"style":"Surface"}]}),
            json!(["sketch Mark"]),
        ),
        (
            "decal",
            json!({"name":"Badge","sketch":"Artwork","body":2,"face":1,"image":1,"wrap":true,"chain_faces":false}),
            json!(["sketch Artwork"]),
        ),
        (
            "core_cavity",
            json!({"name":"Mold","part_body":1,"workpiece_body":2,"inserts":[3],"runoff":[{"work_surface":1,"body":1}],"hole_patches":[{"work_surface":2,"body":1}],"pull":[0,0,2],"tolerance_mm":0.0005}),
            json!([]),
        ),
        (
            "client_feature",
            json!({"name":"Group","feature_type":"Unit","elements":[{"kind":"feature","name":"Hole"},{"kind":"plane","name":"Top"}],"inputs":[{"kind":"path","name":"Rail"}]}),
            json!(["feature Hole", "path Rail", "plane Top"]),
        ),
        (
            "revise_feature",
            json!({"feature":"B","definition":{"kind":"bend_part","shape":{"kind":"radius_arc_length","radius_mm":10,"arc_length_mm":6},"side":"negative"}}),
            json!(["feature B"]),
        ),
        (
            "revise_feature",
            json!({"feature":"M","definition":{"kind":"mark","groups":[{"sketch":"S","text_boxes":[1]}]}}),
            json!(["feature M", "sketch S"]),
        ),
    ] {
        let v = c.ok("validate_model", step(op, input));
        assert_eq!(v["existing_references"], refs, "{v}");
        assert_eq!(v["requires_sheet_metal"], false);
    }
    for (op, input) in [
        (
            "bend_part",
            json!({"name":"B","sketch":"S","line":0,"body":1,"shape":{"kind":"radius_angle","radius_mm":1,"angle_deg":25},"side":"positive"}),
        ),
        ("mark", json!({"name":"L","groups":[]})),
        ("mark", json!({"name":"L","groups":[{"sketch":"S"}]})),
        (
            "mark",
            json!({"name":"L","groups":[{"sketch":"S","curves":[{"kind":"point","index":1}]}]}),
        ),
        (
            "mark",
            json!({"name":"L","groups":[{"sketch":"S","text_boxes":[1]},{"sketch":"s","text_boxes":[1]}]}),
        ),
        (
            "decal",
            json!({"name":"D","sketch":"S","body":1,"face":1,"image":0}),
        ),
        (
            "client_feature",
            json!({"name":"G","feature_type":"Set","elements":[{"kind":"feature","name":"g"}]}),
        ),
        (
            "client_feature",
            json!({"name":"G","feature_type":"Set","elements":[{"kind":"sketch","name":"S"}],"inputs":[{"kind":"sketch","name":"s"}]}),
        ),
        (
            "client_feature",
            json!({"name":"G","feature_type":"Set","elements":[{"kind":"feature","name":"B"}],"inputs":[{"kind":"point","name":"Q"}]}),
        ),
        (
            "core_cavity",
            json!({"name":"P","part_body":1,"workpiece_body":1,"runoff":[{"body":3}],"pull":[1,0,0]}),
        ),
        (
            "core_cavity",
            json!({"name":"P","part_body":1,"workpiece_body":2,"runoff":[],"pull":[1,0,0]}),
        ),
        (
            "core_cavity",
            json!({"name":"P","part_body":1,"workpiece_body":2,"runoff":[{"body":3}],"pull":[0,0,0]}),
        ),
        (
            "core_cavity",
            json!({"name":"P","part_body":1,"workpiece_body":2,"runoff":[{"body":3}],"hole_patches":[{"body":3}],"pull":[1,0,0]}),
        ),
        (
            "core_cavity",
            json!({"name":"P","part_body":1,"workpiece_body":2,"runoff":[{"work_surface":0,"body":1}],"pull":[1,0,0]}),
        ),
        (
            "revise_feature",
            json!({"feature":"L","definition":{"kind":"mark","groups":[{"sketch":"S","style":" ","text_boxes":[1]}]}}),
        ),
    ] {
        let r = c.call("validate_model", step(op, input.clone()));
        assert_eq!(r["result"]["isError"], true, "{input} -> {r}");
    }
    rejected(
        &mut c,
        json!([{"op":"mark","input":{"name":"Bad","groups":[{"sketch":"Unknown","text_boxes":[1]}]}}]),
        "Unknown sketch",
    );
}

#[test]
fn bend_plan_reciprocity() {
    let mut c = Client::new();
    for r in [1., 12., 50.] {
        for deg in [10.0_f64, 45., 90., 180., 270., 359.] {
            let length = r * deg.to_radians();
            for shape in [
                json!({"kind":"radius_angle","radius_mm":r,"angle_deg":deg}),
                json!({"kind":"radius_arc_length","radius_mm":r,"arc_length_mm":length}),
                json!({"kind":"arc_length_angle","arc_length_mm":length,"angle_deg":deg}),
            ] {
                let v = c.ok("bend_plan", json!({"shape":shape}));
                let h = deg.to_radians() / 2.;
                for (key, target) in [
                    ("radius_mm", r),
                    ("arc_length_mm", length),
                    ("angle_deg", deg),
                    ("chord_mm", 2. * r * h.sin()),
                    ("sagitta_mm", r * (1. - h.cos())),
                ] {
                    assert!(
                        (v[key].as_f64().unwrap() - target).abs() < 1e-9,
                        "{key} {v}"
                    );
                }
            }
        }
    }
    for v in [
        json!({"kind":"radius_angle","radius_mm":1,"angle_deg":360}),
        json!({"kind":"radius_arc_length","radius_mm":1,"arc_length_mm":7}),
        json!({"kind":"arc_length_angle","arc_length_mm":2,"angle_deg":0}),
        json!({"kind":"arc_length_angle","arc_length_mm":0.001,"angle_deg":100}),
        json!({"kind":"radius_angle","radius_mm":0,"angle_deg":180}),
    ] {
        let r = c.call("bend_plan", json!({"shape":v}));
        assert_eq!(r["result"]["isError"], true, "{r}");
    }
}

fn scenario_part_specialties(c: &mut Client) {
    let recipe = |s: &str| {
        serde_json::from_slice::<Value>(&std::fs::read(format!("examples/{s}.json")).unwrap())
            .unwrap()
    };
    let volume = |c: &mut Client, key: &Value| {
        c.ok("mass_properties", json!({"document_id":key}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    let version = |c: &mut Client, key: &Value| {
        c.ok("part_tree", json!({"document_id":key,"group":"bodies"}))["geometry_version"].clone()
    };
    let bend = c.ok("build_model", recipe("bend_part"));
    let id = &bend["document"]["document_id"];
    let detail = &bend["result"]["steps"][4]["definition"];
    assert_eq!(detail["native_type"], 83458);
    let v = version(c, id);
    let change = json!({"document_id":id,"geometry_version":v,"input":{"feature":"StripBend","definition":{"kind":"bend_part","shape":{"kind":"radius_angle","radius_mm":18,"angle_deg":60}}}});
    let edited = c.ok("revise_feature", change.clone());
    let revised = &edited["result"]["steps"][0]["definition"];
    assert_eq!(
        revised["InputOne"]["parameter"],
        detail["InputOne"]["parameter"]
    );
    assert_eq!(
        revised["InputTwo"]["parameter"],
        detail["InputTwo"]["parameter"]
    );
    assert!((revised["angle_deg"].as_f64().unwrap() - 60.).abs() < 1e-8);
    assert_ne!(v, version(c, id));
    assert_eq!(c.call("revise_feature", change)["result"]["isError"], true);
    let marked = c.ok("build_model", recipe("mark_plate"));
    let id = &marked["document"]["document_id"];
    let styles = c.ok("mark_styles", json!({"document_id":id}));
    let group = &marked["result"]["steps"][4]["definition"]["groups"][0];
    assert_eq!(group["style"], styles["active"]);
    assert_eq!(group["count"], 2);
    let changed=c.ok("revise_feature",json!({"document_id":id,"geometry_version":styles["geometry_version"],"input":{"feature":"Registration","definition":{"kind":"mark","groups":[{"sketch":"DatumMark","style":styles["active"],"curves":[{"kind":"circle","index":1}]}]}}}));
    assert_eq!(
        changed["result"]["steps"][0]["definition"]["groups"][0]["count"],
        1
    );
    let mut plate = recipe("mark_plate");
    plate["steps"].as_array_mut().unwrap().truncate(3);
    let base = c.ok("build_model", plate);
    let id = &base["document"]["document_id"];
    let faces=c.ok("select_geometry",json!({"source":{"document_id":id},"selection":"faces","geometry":"plane","body":1,"normal":[0,0,1]}));
    assert_eq!(faces["total"], 1);
    let face = &faces["items"][0]["index"];
    let dir = tempfile::tempdir().unwrap();
    let image = dir.path().join("badge.png");
    let mut encoder = png::Encoder::new(std::fs::File::create(&image).unwrap(), 16, 16);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    let data: Vec<u8> = (0..256)
        .flat_map(|i| {
            if i % 16 > i / 16 {
                [0, 60, 90]
            } else {
                [235, 210, 100]
            }
        })
        .collect();
    encoder
        .write_header()
        .unwrap()
        .write_image_data(&data)
        .unwrap();
    let ver = version(c, id);
    let badge=c.ok("build_model",json!({"document_id":id,"geometry_version":ver,"steps":[
        {"op":"sketch","input":{"name":"Print","plane":"Top","entities":[{"kind":"image","path":image,"at":[0,0],"width_mm":8}]}},
        {"op":"decal","input":{"name":"Badge","sketch":"Print","image":1,"body":1,"face":face,"chain_faces":false}}
    ]}));
    assert_eq!(
        badge["result"]["steps"][1]["definition"]["chain_faces"],
        false
    );
    assert!((volume(c, id) - 19200.).abs() < 0.01);
    let old_name = &badge["result"]["steps"][1]["definition"]["image_name"];
    let replacement = dir.path().join("replacement.png");
    let mut encoder = png::Encoder::new(std::fs::File::create(&replacement).unwrap(), 16, 16);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    encoder
        .write_header()
        .unwrap()
        .write_image_data(&data.iter().map(|v| 255 - v).collect::<Vec<_>>())
        .unwrap();
    let mut request = json!({"document_id":id,"geometry_version":version(c,id),"input":{"feature":"Badge","definition":{
        "kind":"decal","replacement":{"source":"file","path":replacement,"at":[2,-1],"width_mm":14},"expected_image":old_name
    }}});
    let changed = c.ok("revise_feature", request.clone());
    let image = &changed["result"]["steps"][0]["definition"];
    assert_eq!(image["image"], 2);
    assert_eq!(image["previous_image"], *old_name);
    assert_ne!(image["image_name"], *old_name);
    assert_eq!(image["added_embedded_image"], true);
    assert!((image["width_mm"].as_f64().unwrap() - 14.).abs() < 1e-5);
    request["geometry_version"] = version(c, id);
    assert_eq!(
        c.call("revise_feature", request.clone())["result"]["isError"],
        true
    );
    request["geometry_version"] = version(c, id);
    request["input"]["definition"] = json!({"kind":"decal","expected_image":image["image_name"],
        "replacement":{"source":"sketch","sketch":"Print","image":1}});
    let restored = c.ok("revise_feature", request);
    let original = &restored["result"]["steps"][0]["definition"];
    assert_eq!(original["image_name"], *old_name);
    assert_eq!(original["face_internal_name"], image["face_internal_name"]);
    assert_eq!(original["chain_faces"], false);
    assert!((volume(c, id) - 19200.).abs() < 0.01);
    let group = c.ok("build_model", recipe("feature_group"));
    assert_eq!(group["result"]["steps"][4]["definition"]["elements"], 1);
    assert!(
        (volume(c, &group["document"]["document_id"]) - (19200. - 50. * std::f64::consts::PI))
            .abs()
            < 0.01
    );
    let mold = c.ok("build_model", recipe("mold_pair"));
    let pair = &mold["result"]["steps"][12]["definition"];
    assert!(
        pair["core"].is_string() && pair["cavity"].is_string() && pair["core"] != pair["cavity"]
    );
    let bodies = c.ok(
        "part_tree",
        json!({"document_id":mold["document"]["document_id"],"group":"bodies"}),
    );
    let id = &mold["document"]["document_id"];
    let runoff = recipe("mold_pair")["steps"][12]["input"]["runoff"].clone();
    for (direction, tolerance) in [(-1., 0.001), (1., 0.0008)] {
        let latest = version(c, id);
        let edited=c.ok("revise_feature",json!({"document_id":id,"geometry_version":latest,"input":{
            "feature":"Mold","definition":{"kind":"core_cavity","pull":[0,0,direction],"tolerance_mm":tolerance,"runoff":runoff}
        }}));
        let data = &edited["result"]["steps"][0]["definition"];
        assert_eq!(data["input_counts"]["RunoffSurfaces"], 4);
        assert_eq!(data["pull"][2], direction);
        assert!((data["tolerance_mm"].as_f64().unwrap() - tolerance).abs() < 1e-9);
        for key in ["core", "cavity"] {
            assert_eq!(data[key], pair[key]);
        }
    }
    for name in [&pair["core"], &pair["cavity"]] {
        assert!(
            bodies["items"]
                .as_array()
                .unwrap()
                .iter()
                .any(|b| &b["name"] == name && b["solid"] == true)
        );
    }
}

#[test]
#[ignore = "Optional nested IAM"]
fn assembly_feature_preflight() {
    let Ok(root) = std::env::var("INVENTOR_TEST_NESTED") else {
        return;
    };
    let mut c = Client::new();
    let source = json!({"path":std::path::Path::new(&root).join("main_assembly.iam")});
    let page = c.ok(
        "assembly_cut_edges",
        json!({"source":source,"occurrence":"platform_redrawn:1","body":1}),
    );
    let e = &page["edges"]["items"][28];
    assert_eq!(e["eligible"], true, "{e}");
    assert!((e["length_mm"].as_f64().unwrap() - 23.).abs() < 1e-6);
    let mut feature = json!({"name":"EdgeBreak","geometry_version":page["geometry_version"],"operation":{"kind":"chamfer","target":page["target"],"bevel":{"edges":[29],"distance_mm":0.25}}});
    let result = c.ok(
        "assembly_feature_plan",
        json!({"source":source,"feature":feature}),
    );
    assert_eq!(result["can_apply"], false);
    assert!(result.get("fingerprint").is_none());
    assert!(
        result["diagnostics"]["edges"][0]["section_mm2"]
            .as_f64()
            .unwrap()
            > 0.
    );
    feature["geometry_version"] = json!("stale");
    assert_eq!(
        c.call(
            "assembly_feature_plan",
            json!({"source":source,"feature":feature})
        )["result"]["isError"],
        true
    );
}

fn scenario_assembly_finishes(c: &mut Client, id: &Value, occ: &Value) {
    let source = json!({"document_id":id});
    let page = c.ok(
        "assembly_cut_edges",
        json!({"source":source,"occurrence":occ,"body":1}),
    );
    let row = page["edges"]["items"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|r| {
            r["eligible"] == true
                && r["curve_type"] == 5123
                && r["section_deg"]
                    .as_f64()
                    .is_some_and(|a| (a - 90.).abs() < 1e-5)
        })
        .max_by(|a, b| {
            a["length_mm"]
                .as_f64()
                .partial_cmp(&b["length_mm"].as_f64())
                .unwrap()
        })
        .expect("Right angle on second plate");
    let edge = &row["index"];
    let face = &row["faces"][0];
    let normal = row["normals"][0]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_f64().unwrap() * 0.1)
        .collect::<Vec<_>>();
    let target = &page["target"];
    for (i,operation) in [
 json!({"kind":"fillet","target":target,"groups":[{"kind":"constant","edges":[edge],"radius_mm":0.1}]}),
 json!({"kind":"move_face","target":target,"faces":[face],"motion":{"kind":"translate","delta_mm":normal}}),
 json!({"kind":"chamfer","target":target,"bevel":{"edges":[edge],"distance_mm":0.15,"angle_deg":40.,"reference_face":face}}),
 json!({"kind":"chamfer","target":target,"bevel":{"edges":[edge],"distance_mm":0.15,"second_mm":0.1,"reference_face":face}}),
 json!({"kind":"chamfer","target":target,"bevel":{"edges":[edge],"distance_mm":0.15}}),
 json!({"kind":"client","feature_type":"Shop","elements":[{"kind":"feature","name":"EdgeBreak"}]})
 ].into_iter().enumerate(){
 let tree=c.ok("assembly_feature_tree",json!({"source":source,"kind":"feature"}));
 let name=if i==5{"ShopGroup"}else{"EdgeBreak"};
 let feature=json!({"geometry_version":tree["geometry_version"],"name":name,"operation":operation});
 let review=json!({"source":source,"feature":feature});
 let plan=c.ok("assembly_feature_plan",review.clone());
 assert_eq!(plan["can_apply"],true,"{plan}");
 let args=json!({"document_id":id,"feature":feature,"fingerprint":plan["fingerprint"]});
 let mut stale=args.clone();
 stale["feature"]["name"]=json!("Other");
 assert_eq!(c.call("assembly_feature_trial",stale)["result"]["isError"],true);
 let trial=c.ok("assembly_feature_trial",args.clone());
 assert_eq!(trial["rollback_verified"],true);
 assert_eq!(c.ok("assembly_feature_plan",review)["fingerprint"],plan["fingerprint"]);
 if i<5{assert_eq!(trial["result"]["participant"],*occ);}
 if i>=4{
 let result=c.ok("assembly_feature",args);
 assert_eq!(result["result"]["feature"],name);
 assert_eq!(result["result"]["health"],11778);
 }
 }
}

fn plastic_cases() -> Vec<Value> {
    [
        "boss",
        "grill",
        "tongue",
        "socket",
        "rest",
        "hook",
        "keeper",
        "blind",
        "chamfer_tongue",
        "chamfer_socket",
        "round_tongue",
        "round_socket",
        "draft_rest",
        "polygon_rest",
        "profile_grill",
    ]
    .iter()
    .map(|name| {
        let file = std::fs::read_to_string(format!("examples/plastic_{name}.json")).unwrap();
        let job: Value = serde_json::from_str(&file).unwrap();
        job["steps"][0]["input"].clone()
    })
    .collect()
}
fn resize_case(spec: &Value) -> Value {
    let mut next = spec.clone();
    let k = match next["shape"]["kind"].as_str().unwrap() {
        "boss" => "bore_mm",
        "lip" => "rise_mm",
        "snap_fit" => "width_mm",
        "rest" | "polygon_rest" => "seat_rise_mm",
        "profile_grill" => "corner_radius_mm",
        "grill" => {
            next["shape"]["web_mm"][0] = json!(2.2);
            return next;
        }
        _ => unreachable!(),
    };
    next["shape"][k] = json!(next["shape"][k].as_f64().unwrap() + 0.25);
    next
}
#[test]
fn plastic_design_and_view() {
    let mut c = Client::new();
    for spec in plastic_cases() {
        let report = c.ok("plastic_plan", spec.clone());
        let plan = &report["model"];
        for key in ["parametric_job", "snapshot"] {
            let check = c.ok("validate_model", report[key].clone());
            assert_eq!(check["valid"], true);
        }
        let preview = c.call("plastic_view", json!({"design":spec,"size":192}));
        let content = &preview["result"]["content"];
        assert_eq!(content[1]["mimeType"], "image/png", "{preview}");
        let info: Value = serde_json::from_str(content[0]["text"].as_str().unwrap()).unwrap();
        let predicted = plan["volume_mm3"].as_f64().unwrap();
        assert!(
            (info["parts"][0]["display_volume_mm3"].as_f64().unwrap() / predicted - 1.).abs()
                < 0.001
        );
        let next = resize_case(&spec);
        let change = c.ok(
            "plastic_resize_plan",
            json!({"current":spec,"replacement":next}),
        );
        assert_eq!(change["changes"].as_array().unwrap().len(), 1);
        assert_eq!(
            change["after_mm3"],
            c.ok("plastic_plan", next)["model"]["volume_mm3"]
        );
        assert_eq!(
            c.call(
                "plastic_resize_plan",
                json!({"current":spec,"replacement":spec})
            )["result"]["isError"],
            true
        );
    }
}
#[test]
fn plastic_draft_sections_and_round_corners() {
    let mut c = Client::new();
    let cases = plastic_cases();
    let rest = cases
        .iter()
        .find(|s| s["shape"]["foot_draft_deg"].is_number())
        .unwrap();
    let mut straight = rest.clone();
    for k in ["foot_draft_deg", "seat_draft_deg"] {
        straight["shape"][k] = json!(0.);
    }
    let plan = c.ok("plastic_plan", straight.clone());
    let model = &plan["model"];
    assert_eq!(model["metrics"]["seat_area_mm2"], 112.);
    assert_eq!(model["metrics"]["ledge_mm"], json!([4.5, 6.]));
    assert_eq!(model["volume_mm3"], 7584.);
    assert_eq!(plan["snapshot"]["steps"].as_array().unwrap().len(), 8);
    let changed = c.ok("plastic_plan", rest.clone());
    let steps = &changed["snapshot"]["steps"];
    assert_eq!(steps[2]["input"]["offset_mm"], 2.5);
    assert_eq!(steps[5]["input"]["offset_mm"], 7.5);
    assert_eq!(steps[4]["input"]["taper_deg"], -8.);
    assert_eq!(steps[7]["input"]["taper_deg"], -5.);
    let edit = c.ok(
        "plastic_resize_plan",
        json!({"current":straight,"replacement":rest}),
    );
    assert_eq!(edit["changes"].as_array().unwrap().len(), 2);
    assert!(
        edit["changes"][0]["after_deg"].is_number() && edit["delta_mm3"].as_f64().unwrap() < 0.
    );
    for (field, value) in [
        ("foot_draft_deg", 50.),
        ("seat_draft_deg", 85.),
        ("seat_draft_deg", -89.),
        ("foot_draft_deg", 90.),
    ] {
        let mut bad = rest.clone();
        bad["shape"][field] = json!(value);
        assert_eq!(c.call("plastic_plan", bad)["result"]["isError"], true);
    }
    for name in ["Sill_FootDraft", "Sill_SeatDraft"] {
        let job = json!({"steps":[{"op":"plastic","input":rest},{"op":"add_parameter","input":{"name":name,"expression":"1","units":"mm"}}]});
        assert_eq!(c.call("validate_model", job)["result"]["isError"], true);
    }
    let mut rounded = 0;
    for spec in cases
        .iter()
        .filter(|s| s["shape"]["kind"] == "lip" && s["shape"]["corner_radius_mm"].is_number())
    {
        let plan = c.ok("plastic_plan", spec.clone());
        assert_eq!(
            plan["model"]["metrics"]["corner_radii_mm"]["socket_inner"],
            6.75
        );
        let arcs = plan["snapshot"]["steps"]
            .as_array()
            .unwrap()
            .iter()
            .flat_map(|s| s["input"]["entities"].as_array())
            .flatten()
            .filter(|e| e["kind"] == "arc")
            .count();
        assert_eq!(arcs, 8);
        for k in ["corner_chamfer_mm", "corner_radius_mm"] {
            let mut bad = spec.clone();
            bad["shape"][k] = json!(2.);
            assert_eq!(c.call("plastic_plan", bad)["result"]["isError"], true);
        }
        rounded += 1;
    }
    assert_eq!(rounded, 2);
}
#[test]
fn plastic_impact_and_conflicts() {
    let mut c = Client::new();
    let cases = plastic_cases();
    let mut recipe = json!({"steps":[{"op":"plastic","input":cases[0]},{"op":"edit_feature","input":{"feature":"Post_Bore","suppressed":true}}]});
    let impact = c.ok("recipe_impact", json!({"recipe":recipe,"step":1}));
    assert_eq!(impact["steps"][1]["direct_inputs"], json!([1]));
    recipe["steps"][1] =
        json!({"op":"add_parameter","input":{"name":"Post_Outer","expression":"1","units":"mm"}});
    assert_eq!(
        c.call("validate_model", recipe.clone())["result"]["isError"],
        true
    );
    recipe["steps"][1]["input"]["name"] = json!("Extra");
    recipe["steps"].as_array_mut().unwrap().reverse();
    assert_eq!(c.call("validate_model", recipe)["result"]["isError"], true);
    for spec in &cases[2..4] {
        let v = c.ok(
            "plastic_view",
            json!({"design":spec,"pair_gap_mm":3.0,"size":128}),
        );
        assert_eq!(v["parts"].as_array().unwrap().len(), 2);
    }
}
fn scenario_plastic() {
    let mut c = Client::new();
    for (i, spec) in plastic_cases().into_iter().enumerate() {
        let plan = c.ok("plastic_plan", spec.clone());
        let built = if i % 2 == 0 {
            c.ok("plastic", json!({"input":spec}))
        } else {
            c.ok("build_model", plan["parametric_job"].clone())
        };
        let id = &built["document"]["document_id"];
        let after = resize_case(&spec);
        let new = c.ok("plastic_plan", after.clone());
        let mut resize =
            json!({"document_id":id,"geometry_version":"stale","current":spec,"replacement":after});
        assert_eq!(
            c.call("plastic_resize", resize.clone())["result"]["isError"],
            true
        );
        resize["geometry_version"] = built["result"]["geometry_version"].clone();
        let actual = c.ok("plastic_resize", resize.clone());
        let before = actual["result"]["before"]["volume_mm3"].as_f64().unwrap();
        let result = actual["result"]["after"]["volume_mm3"].as_f64().unwrap();
        assert!((before - plan["model"]["volume_mm3"].as_f64().unwrap()).abs() < 1e-3);
        assert!((result - new["model"]["volume_mm3"].as_f64().unwrap()).abs() < 1e-3);
        assert_eq!(c.call("plastic_resize", resize)["result"]["isError"], true);
        let read = c.ok("mass_properties", json!({"document_id":id}));
        assert!((read["volume_mm3"].as_f64().unwrap() - result).abs() < 0.01);
    }
}

fn rule_job() -> Value {
    serde_json::from_str(include_str!("../examples/rule_fillet.json")).unwrap()
}
#[test]
fn rule_inputs() {
    let mut c = Client::new();
    let data = rule_job();
    assert_eq!(c.ok("validate_model", data.clone())["valid"], true);
    for (key, v) in [
        ("expected_edges", Value::Null),
        ("body", json!(0)),
        ("groups", json!([])),
        ("exclude", json!([{"side":"any"}])),
    ] {
        let mut job = data.clone();
        job["steps"][2]["input"]["rule"][key] = v;
        assert_eq!(c.call("validate_model", job)["result"]["isError"], true);
    }
    let mut job = data.clone();
    job["steps"][2]["input"]["rule"]["groups"][0]["include"][0]["adjacent"][0]["feature"] =
        json!("Blank");
    assert_eq!(
        c.ok("recipe_impact", json!({"recipe":job,"step":3}))["steps"][2]["direct_inputs"],
        json!([2])
    );
    job["steps"][2]["input"]["rule"]["groups"][0]["include"][0]["adjacent"][0]["feature"] =
        json!("Typo");
    assert_eq!(c.call("validate_model", job)["result"]["isError"], true);
}
#[test]
#[ignore = "Uses Inventor 2023 Apprentice and Web sample cube"]
fn rule_cube() {
    let mut c = Client::new();
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    let source = json!({"path":std::path::Path::new(&root).join("my_part1.ipt")});
    let mut rule = rule_job()["steps"][2]["input"]["rule"].clone();
    rule["exclude"][0]["anchor_box_mm"] = json!([[-26, -26, -1], [-25, -25, 1]]);
    let r = c.ok(
        "rule_fillet_plan",
        json!({"source":source,"rule":rule,"diagnostics":true}),
    );
    assert_eq!(r["eligible"], true, "{r}");
    assert_eq!(r["can_apply"], false);
    assert_eq!(r["counts"]["convex"], 12);
    assert_eq!(r["excluded"][0]["edge"], 9);
    assert_eq!(r["groups"][0]["edges"], json!([6, 7, 11]));
    assert_eq!(r["diagnostics"]["edges"].as_array().unwrap().len(), 3);
    let mut all = rule.clone();
    all["groups"][0]["include"] = json!([{"side":"convex"}]);
    all["expected_edges"] = json!(12);
    all["exclude"] = Value::Null;
    let full = c.ok(
        "rule_fillet_plan",
        json!({"source":source,"rule":all,"baseline":r["baseline"]}),
    );
    assert_eq!(full["groups"][0]["all_side"], "convex");
    assert_eq!(full["changes"]["added"].as_array().unwrap().len(), 9);
    assert_eq!(full["changes"]["removed"], json!([]));
    let mut conflict = rule.clone();
    conflict["groups"] = json!([rule["groups"][0], rule["groups"][0]]);
    let result = c.ok("rule_fillet_plan", json!({"source":source,"rule":conflict}));
    assert_eq!(result["eligible"], false);
    assert_eq!(result["conflicting_edges"], json!([6, 7, 11]));
}

fn scenario_rule_fillet() {
    let mut c = Client::new();
    let mut job = rule_job();
    let mut rule = job["steps"].as_array_mut().unwrap().pop().unwrap()["input"]["rule"].clone();
    let base = c.ok("build_model", job);
    let doc = &base["document"]["document_id"];
    let source = json!({"document_id":doc});
    let live = c.ok("rule_fillet_plan", json!({"source":source,"rule":rule}));
    assert_eq!(live["can_apply"], true, "{live}");
    let fp = &live["fingerprint"];
    let mut args = json!({"document_id":doc,"rule":rule,"fingerprint":fp,"geometry_version":live["geometry_version"]});
    args["rule"]["groups"][0]["radius_mm"] = json!(3.);
    assert_eq!(
        c.call("rule_fillet_trial", args.clone())["result"]["isError"],
        true
    );
    args["rule"] = rule.clone();
    let trial = c.ok("rule_fillet_trial", args);
    assert_eq!(trial["rollback_verified"], true);
    let change=c.ok("rule_fillet",json!({"document_id":doc,"geometry_version":live["geometry_version"],"input":{"rule":rule,"fingerprint":fp}}));
    let result = &change["result"]["steps"][0];
    let expected = 3. * (4. - std::f64::consts::PI) * 10.;
    assert!(
        (result["before_mm3"].as_f64().unwrap() - result["after_mm3"].as_f64().unwrap() - expected)
            .abs()
            < 0.01
    );
    let query = json!({"document_id":doc,"name":"Outside"});
    let saved = c.ok("rule_fillet_saved", query.clone());
    assert_eq!(saved["record"]["baseline"], live["baseline"]);
    rule["exclude"] = Value::Null;
    rule["expected_edges"] = json!(4);
    rule["groups"][0]["radius_mm"] = json!(1.);
    let review = json!({"document_id":doc,"geometry_version":saved["geometry_version"],"name":"Outside","replacement":rule});
    let proposal = c.ok("rule_fillet_review", review.clone());
    assert_eq!(proposal["rollback_verified"], true);
    assert_eq!(
        proposal["review"]["changes"]["added"]
            .as_array()
            .unwrap()
            .len(),
        1
    );
    assert_eq!(c.ok("rule_fillet_saved", query.clone()), saved);
    let stale = json!({"review":review,"fingerprint":"wrong"});
    assert_eq!(
        c.call("rule_fillet_replace", stale)["result"]["isError"],
        true
    );
    assert_eq!(c.ok("rule_fillet_saved", query.clone()), saved);
    c.ok(
        "rule_fillet_replace",
        json!({"review":review,"fingerprint":proposal["fingerprint"]}),
    );
    let after = c.ok("rule_fillet_saved", query);
    assert_eq!(after["record"]["baseline"].as_array().unwrap().len(), 4);
    assert_eq!(after["record"]["rule"]["groups"][0]["radius_mm"], 1.);
}

fn reduced_job() -> Value {
    serde_json::from_str(include_str!("../examples/reduce_nurbs.json")).unwrap()
}

#[test]
fn remove_interior_knot_recipe() {
    let mut c = Client::new();
    let mut job = reduced_job();
    assert_eq!(c.ok("validate_model", job.clone())["valid"], true);
    for i in [2, 4] {
        let input = &job["steps"][i]["input"]["change"];
        let p = c.ok("refine_nurbs", input.clone());
        assert!(p["removals"][0]["bound_mm"].as_f64().unwrap() < 1e-8);
        assert!(p["change"]["max_sample_displacement_mm"].as_f64().unwrap() < 1e-8);
        let before = p["change"]["pole_count_before"].as_i64().unwrap();
        assert_eq!(p["change"]["pole_count_after"], before - 1);
    }
    for index in [0, 1, 3, 5, 6, 7, 9, 10] {
        job["steps"][2]["input"]["change"]["edits"][0]["index"] = json!(index);
        assert_eq!(
            c.call("validate_model", job.clone())["result"]["isError"],
            true
        );
    }
}
#[test]
fn spline_segments_and_edited_sources() {
    let mut c = Client::new();
    let input = reduced_job()["steps"][4]["input"]["change"].clone();
    let data = c.ok(
        "spline_segment_plan",
        json!({"source":input["source"],"rule":{"range":[0.2,0.8],"edits":input["edits"]}}),
    );
    assert_eq!(data["crosses_seam"], false);
    assert!(data["max_sample_error_mm"].as_f64().unwrap() < 1e-8);
    assert_eq!(
        data["result"]["spatial"]["poles_mm"]
            .as_array()
            .unwrap()
            .len(),
        3
    );
    let looped=c.ok("spline_segment_plan",json!({"source":reduced_job()["steps"][2]["input"]["change"]["source"],"rule":{"range":[0.82,0.15]}}));
    assert_eq!(looped["crosses_seam"], true);
    assert_eq!(looped["after"]["native_closed"], false);
    for range in [
        [0.9, 0.4],
        [0., 0.],
        [0.3, 0.3],
        [0., 1.1],
        [-0.1, 0.5],
        [1., 0.5],
    ] {
        assert_eq!(
            c.call(
                "spline_segment_plan",
                json!({"source":input["source"],"rule":{"range":range}})
            )["result"]["isError"],
            true
        );
    }
}

fn scenario_spline_links(c: &mut Client) {
    let reduced = c.ok("build_model", reduced_job());
    let d = &reduced["document"]["document_id"];
    let vol = |c: &mut Client, doc: &Value| {
        c.ok("mass_properties", json!({"document_id":doc}))["volume_mm3"]
            .as_f64()
            .unwrap()
    };
    assert!((vol(c, d) - 1600.).abs() < 0.1);
    let job = control_knots_recipe();
    let part = c.ok(
        "build_model",
        json!({"steps":&job["steps"].as_array().unwrap()[..3]}),
    );
    let doc = &part["document"]["document_id"];
    let initial = vol(c, doc);
    for (sketch, spatial) in [("KnotCap", false), ("KnotRail", true)] {
        let query = json!({"document_id":doc,"spatial":spatial,"sketch":sketch,"index":1});
        let source = c.ok("inspect_control_spline", query.clone());
        let review = json!({"document_id":doc,"geometry_version":source["geometry_version"],"sketch":sketch,"spatial":spatial,"action":{"kind":"create","basis":"control","index":1,"fingerprint":source["fingerprint"],"rule":{"range":[0.2,0.7],"by_length":true}}});
        let trial = c.ok("spline_link_review", review.clone());
        assert_eq!(trial["rollback_verified"], true);
        assert_eq!(trial["fits"], true, "{trial}");
        assert_eq!(
            c.ok("inspect_control_spline", query.clone())["fingerprint"],
            source["fingerprint"]
        );
        let apply = json!({"review":review,"fingerprint":trial["fingerprint"]});
        let result = c.ok("spline_link_apply", apply.clone());
        assert_eq!(result["result"]["target_index"], 1);
        assert_eq!(
            c.call("spline_link_apply", apply)["result"]["isError"],
            true
        );
        let linked = c.ok("spline_link_status", query.clone());
        assert_eq!(linked["input"]["source_changed"], false);
        let curve = c.ok("inspect_control_spline", query.clone());
        c.ok("insert_control_knots",json!({"document_id":doc,"geometry_version":curve["geometry_version"],"input":{"sketch":sketch,"spatial":spatial,"index":1,"fingerprint":curve["fingerprint"],"fractions":[0.45]}}));
        let dirty = c.ok("spline_link_status", query.clone());
        assert_eq!(dirty["input"]["source_changed"], true);
        assert_eq!(dirty["input"]["topology_changed"], true);
        let refresh = json!({"document_id":doc,"geometry_version":dirty["target"]["geometry_version"],"spatial":spatial,"sketch":sketch,"action":{"kind":"refresh","index":1}});
        let plan = c.ok("spline_link_review", refresh.clone());
        assert_eq!(plan["fits"], true, "{plan}");
        assert_eq!(c.ok("spline_link_status", query.clone()), dirty);
        c.ok(
            "spline_link_apply",
            json!({"review":refresh,"fingerprint":plan["fingerprint"]}),
        );
        let final_state = c.ok("spline_link_status", query);
        assert_eq!(
            final_state["target"]["reference_hash"],
            linked["target"]["reference_hash"]
        );
        assert_eq!(final_state["input"]["source_changed"], false);
        assert!((vol(c, doc) - initial).abs() < 0.1);
    }
    let query = json!({"document_id":doc});
    let inventory = c.ok("spline_links", query.clone());
    assert_eq!(inventory["count"], 2, "{inventory}");
    let mut targets: Vec<_> = inventory["links"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v["selection"].clone())
        .collect();
    let params = c.ok("parameters", query.clone());
    let width = params["parameters"]
        .as_array()
        .unwrap()
        .iter()
        .find(|r| r["name"] == "KnotDim_1")
        .unwrap();
    let mut r = json!({"document_id":doc,"geometry_version":inventory["geometry_version"],"targets":targets,
        "changes":[{"name":"KnotDim_1","expected":width["expression"],"expression":"42 mm","min_mm":41,"max_mm":43}]});
    let denied = c.ok("spline_sync_review", r.clone());
    assert_eq!(denied["fits"], false, "{denied}");
    assert_eq!(denied["rollback_verified"], true);
    assert_eq!(c.ok("parameters", query.clone()), params);
    for t in &mut targets {
        t["max_endpoint_move_mm"] = json!(5);
    }
    r["targets"] = json!(targets);
    let review = c.ok("spline_sync_review", r.clone());
    assert_eq!(review["fits"], true, "{review}");
    assert_eq!(review["trial"]["updated"], 1);
    assert_eq!(c.ok("spline_links", query.clone()), inventory);
    let apply = json!({"review":r,"fingerprint":review["fingerprint"]});
    let result = c.ok("spline_sync_apply", apply.clone());
    assert_eq!(result["result"], review["trial"]);
    assert_eq!(
        c.call("spline_sync_apply", apply)["result"]["isError"],
        true
    );
    let updated = c.ok("spline_links", query.clone());
    let watch = c.ok(
        "watch_spline_links",
        json!({"document_id":doc,"geometry_version":updated["geometry_version"],"targets":targets,
        "watch":{"interval_seconds":2,"duration_seconds":60}}),
    );
    let curve = c.ok(
        "inspect_control_spline",
        json!({"document_id":doc,"spatial":true,"sketch":"KnotRail","index":1}),
    );
    c.ok("insert_control_knots",json!({"document_id":doc,"geometry_version":curve["geometry_version"],"input":{"sketch":"KnotRail","spatial":true,"index":1,"fingerprint":curve["fingerprint"],"fractions":[0.65]}}));
    let mut last = Value::Null;
    for _ in 0..80 {
        std::thread::sleep(std::time::Duration::from_millis(500));
        last = c.ok("spline_watch_status", json!({}));
        if last["revisions"] == 1 || last["running"] == false {
            break;
        }
    }
    c.ok("stop_spline_watch", json!({"watch_id":watch["watch_id"]}));
    assert_eq!(last["revisions"], 1, "{last}");
    let status = c.ok("spline_links", query);
    assert!(
        status["links"]
            .as_array()
            .unwrap()
            .iter()
            .all(|row| row["source_changed"] == false)
    );
    let section = c.ok("nurbs_section", eccentric_section());
    let blank = c.ok("build_model", section["recipe"].clone());
    assert!(
        (vol(c, &blank["document"]["document_id"]) - section["volume_mm3"].as_f64().unwrap()).abs()
            < 0.1
    );
}

fn eccentric_section() -> Value {
    serde_json::from_str(include_str!("../examples/inputs/nurbs_section.json")).unwrap()
}
#[test]
fn section_moments_and_topology() {
    let mut c = Client::new();
    let p = eccentric_section();
    let data = c.ok("nurbs_section", p.clone());
    let pi = std::f64::consts::PI;
    assert_eq!(data["span_count"], 8);
    for (v, expected) in [
        (&data["area_mm2"], 336. * pi),
        (&data["volume_mm3"], 2016. * pi),
        (&data["centroid_mm"][0], -320. / 336.),
        (&data["centroid_mm"][1], 0.),
        (&data["perimeter_mm"], 56. * pi),
        (&data["surface_area_mm2"], 1008. * pi),
    ] {
        assert!(
            (v.as_f64().unwrap() - expected).abs() < 1e-7,
            "{v} != {expected}"
        );
    }
    assert_eq!(
        c.ok("validate_model", data["recipe"].clone())["valid"],
        true
    );
    let mut reversed = p.clone();
    reversed["loops"][1][0]["poles_mm"]
        .as_array_mut()
        .unwrap()
        .reverse();
    let rev = c.ok("nurbs_section", reversed);
    assert!((rev["volume_mm3"].as_f64().unwrap() - 2016. * pi).abs() < 1e-7);
    for dx in [7., 10., 50.] {
        let mut invalid = p.clone();
        for q in invalid["loops"][1][0]["poles_mm"].as_array_mut().unwrap() {
            q[0] = json!(q[0].as_f64().unwrap() + dx);
        }
        assert_eq!(c.call("nurbs_section", invalid)["result"]["isError"], true);
    }
    let mut open = p;
    open["loops"][0][0]["poles_mm"][0][0] = json!(19);
    assert_eq!(c.call("nurbs_section", open)["result"]["isError"], true);
    assert_eq!(c.ok("spline_watch_status", json!({}))["running"], false);
    assert_eq!(
        c.call("stop_spline_watch", json!({"watch_id":"unknown"}))["result"]["isError"],
        true
    );
}

#[test]
#[ignore = "Requires Autodesk Inventor sample files and Apprentice"]
fn reconstruct_ipt() {
    let mut c = Client::new();
    let root = std::env::var("INVENTOR_TEST_SAMPLES")
        .unwrap_or_else(|_| r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web".into());
    let path = std::path::Path::new(&root).join("my_part1.ipt");
    let original = std::fs::read(&path).unwrap();
    let q = json!({"source":{"path":path},"body":1,"factors":[2.,3.,0.5]});
    let v = c.ok("reconstruct_plan", q.clone());
    assert!((v["volume_mm3"].as_f64().unwrap() - 50.8_f64.powi(3) * 3.).abs() < 1e-5);
    assert_eq!(v["model"]["holes"], json!([]));
    let mut stale = q;
    stale["source"]["geometry_version"] = json!("stale");
    assert_eq!(c.call("reconstruct_plan", stale)["result"]["isError"], true);
    assert_eq!(std::fs::read(path).unwrap(), original);
}

#[test]
fn snap_path_reports_hidden_interference_and_unresolved_separately() {
    let mut c = Client::new();
    let job: Value = serde_json::from_str(include_str!("../examples/plastic_hook.json")).unwrap();
    let mut req = json!({"design":job["steps"][0]["input"],"positions":[{"offset_mm":15,"deflection_mm":0},{"offset_mm":0,"deflection_mm":0}]});
    let samples = c.ok("snap_fit_check", req.clone());
    assert_eq!(samples["positions"][0]["status"], "separated");
    assert_eq!(samples["positions"][1]["status"], "inside_window");
    req["max_depth"] = json!(0);
    let inconclusive = c.ok("snap_fit_path", req.clone());
    assert_eq!(inconclusive["status"], "unresolved");
    assert!(inconclusive["lower_bound_mm"].is_null());
    req["max_depth"] = json!(12);
    let hit = c.ok("snap_fit_path", req.clone());
    assert_eq!(hit["status"], "interference");
    assert_eq!(hit["interference_sample"]["segment"], 1);
    assert!(
        hit["interference_sample"]["sample"]["overlap_mm3"]
            .as_f64()
            .unwrap()
            > 0.
    );
    req["positions"][1] = json!({"offset_mm":14,"deflection_mm":2});
    let clear = c.ok("snap_fit_path", req.clone());
    assert_eq!(clear["status"], "positive_model_bound");
    assert!(clear["lower_bound_mm"].as_f64().unwrap() > 0.);
    req["clearance_mm"] = json!(0.3);
    assert_eq!(c.ok("snap_fit_path", req.clone())["status"], "unresolved");
    req["positions"][0]["offset_mm"] = json!(4.75);
    req["positions"][1]["deflection_mm"] = json!(-1);
    assert_eq!(c.call("snap_fit_path", req)["result"]["isError"], true);
}
#[test]
fn polygonal_seats_and_irregular_grill_guards() {
    let mut c = Client::new();
    let cases = plastic_cases();
    let rest = cases
        .iter()
        .find(|s| s["shape"]["kind"] == "polygon_rest")
        .unwrap();
    let vent = cases
        .iter()
        .find(|s| s["shape"]["kind"] == "profile_grill")
        .unwrap();
    let mut p = rest.clone();
    let invalid = |c: &mut Client, spec: &Value| {
        assert_eq!(
            c.call("plastic_plan", spec.clone())["result"]["isError"],
            true
        );
        assert_eq!(
            c.call(
                "validate_model",
                json!({"steps":[{"op":"plastic","input":spec}]})
            )["result"]["isError"],
            true
        );
    };
    // All three vertices are inside the U, but an edge crosses its notch.
    p["shape"]["seat_mm"] = json!([[21, 42], [37, 20], [57, 42]]);
    invalid(&mut c, &p);
    p["shape"]["seat_mm"] = json!([[21, 18], [42, 18], [52, 24]]);
    c.ok("plastic_plan", p.clone());
    assert_eq!(
        c.call(
            "plastic_resize_plan",
            json!({"current":rest,"replacement":p})
        )["result"]["isError"],
        true
    );
    for malformed in [
        json!([[20, 20], [21, 24], [35, 22]]),
        json!([[20, 20], [21, 20], [22, 20], [21, 25]]),
        json!([[16, 16], [55, 26], [16, 26], [44, 16]]),
    ] {
        p["shape"]["seat_mm"] = malformed;
        invalid(&mut c, &p);
    }
    let mut g = vent.clone();
    g["shape"]["openings"][0]["center_mm"] = json!([3, 3]);
    invalid(&mut c, &g);
    g["shape"]["openings"][0]["center_mm"] = json!([18, 25]);
    invalid(&mut c, &g);
    g["shape"]["openings"][0]["center_mm"] = json!([8, 48]);
    invalid(&mut c, &g);
    g["shape"]["openings"] = json!([{"kind":"polygon","points_mm":[[10,10],[50,10],[50,35],[10,35]]},{"kind":"polygon","points_mm":[[22,22],[28,22],[24,27]]}]);
    invalid(&mut c, &g);
    let mut flat = rest.clone();
    for key in ["foot_draft_deg", "seat_draft_deg"] {
        flat["shape"].as_object_mut().unwrap().remove(key);
    }
    let model = c.ok("plastic_plan", flat.clone());
    assert_eq!(model["snapshot"]["steps"].as_array().unwrap().len(), 8);
    let r = c.ok("plastic_view", json!({"design":flat,"size":192}));
    assert!(
        (r["parts"][0]["display_volume_mm3"].as_f64().unwrap()
            - model["model"]["volume_mm3"].as_f64().unwrap())
        .abs()
            < 1e-6
    );
}

#[test]
fn existing_assembly_cut_transitions() {
    let mut c = Client::new();
    for (name, kind) in [
        ("HalfTurn", "revolve"),
        ("TwoSides", "revolve"),
        ("Channel", "sweep"),
        ("Guided", "sweep"),
        ("Vertices", "sweep"),
        ("Locator", "hole"),
    ] {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("validation/edit")
            .join(format!("{name}.json"));
        let mut req: Value = serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap();
        let response = c.ok("assembly_cut_edit_plan", req.clone());
        assert_eq!(response["can_apply"], false);
        assert!(response.get("fingerprint").is_none());
        assert_eq!(response["state"]["target"]["kind"], kind);
        assert_eq!(response["proposed"]["participants"], json!(["Stock:1"]));
        match name {
            "HalfTurn" => assert_eq!(response["effects"]["removed_deg"], 45.),
            "TwoSides" => assert_eq!(response["effects"]["retained_deg"], 150.),
            "Channel" | "Vertices" => assert_eq!(response["effects"]["path"]["delta_mm"], 4.),
            "Guided" => assert_eq!(response["effects"]["guide"]["after_mm"], 12.),
            _ => assert_eq!(response["effects"]["moves"][0]["distance_mm"], 5.),
        }
        req["source"]["state"] = response["proposed"].clone();
        assert_eq!(
            c.call("assembly_cut_edit_plan", req)["result"]["isError"],
            true
        );
    }
}

#[test]
fn assembly_sweep_trace_and_rebuild_are_distinct() {
    let mut c = Client::new();
    let trace: Value = serde_json::from_str(include_str!("../validation/edit/Trace.json")).unwrap();
    let full: Value =
        serde_json::from_str(include_str!("../validation/edit/Rebuild.json")).unwrap();
    let out = c.ok("assembly_cut_edit_plan", trace.clone());
    assert_eq!(out["effects"]["keeps_feature"], true);
    assert_eq!(out["effects"]["associative"], false);
    let line = &out["proposed"]["definition"]["path"][0];
    assert_eq!(line["source"]["sketch"], "Sketch 4");
    assert_eq!(line["length_mm"], 8.0);
    assert_eq!(out["effects"]["candidate"][0]["source"]["sketch"], "Deeper");
    let rep = c.ok("assembly_cut_edit_plan", full.clone());
    assert_eq!(rep["effects"]["keeps_feature"], false);
    assert_eq!(rep["can_apply"], false);
    assert!(rep.get("fingerprint").is_none());
    let proposed = rep["proposed"]["definition"]["path"].as_array().unwrap();
    assert_eq!(proposed.len(), 3);
    assert_eq!(proposed[1]["source"]["curve"], "arc");
    assert_eq!(proposed[2]["to_mm"], json!([70., 52., 7.]));
    let expected = 3. + 2.5 * std::f64::consts::PI;
    assert!((rep["effects"]["path"]["delta_mm"].as_f64().unwrap() - expected).abs() < 1e-8);
    for i in 0..10 {
        let mut bad = if i < 7 { full.clone() } else { trace.clone() };
        match i {
            0 => bad["change"]["replace_feature_key"] = json!("xxx"),
            1 => bad["change"]["path"][1]["sketch"] = json!("Unexpected"),
            2 => bad["change"]["path"][0]["occurrence"] = json!("Stock:1"),
            3 => bad["change"]["path"] = json!([]),
            4 => bad["change"]["path"][1] = bad["change"]["path"][0].clone(),
            5 => bad["source"]["state"]["definition"]["guide"] = trace["source"]["curves"].clone(),
            6 => {
                bad["change"]
                    .as_object_mut()
                    .unwrap()
                    .remove("replace_feature_key");
            }
            7 => bad["change"]["path"] = full["change"]["path"].clone(),
            8 => bad["source"]["curves"][0]["from_mm"] = json!([70, 40, 19]),
            _ => bad["change"]["path"][0]["sketch"] = json!("Sketch 4"),
        }
        assert_eq!(
            c.call("assembly_cut_edit_plan", bad)["result"]["isError"],
            true,
            "invalid sweep case {i}"
        );
    }
}

#[test]
fn shared_hole_datum_and_linked_distances() {
    let mut c = Client::new();
    let req: Value = serde_json::from_str(include_str!("../validation/edit/Linked.json")).unwrap();
    let out = c.ok("assembly_cut_edit_plan", req.clone());
    assert_eq!(out["effects"]["preserve_expressions"], true);
    assert_eq!(out["effects"]["moves"].as_array().unwrap().len(), 2);
    let pts = &out["proposed"]["definition"]["centers"];
    assert_eq!(pts[0]["position_mm"], json!([-5., 2.]));
    assert_eq!(pts[1]["position_mm"], json!([6., -2.]));
    assert_eq!(pts[1]["driver_indices"], json!([1, 1]));
    for i in 0..9 {
        let mut bad = req.clone();
        let p = &mut bad["source"]["state"]["definition"]["centers"];
        match i {
            0 => p[0]["driver_indices"] = json!([2, 2]),
            1 => p[1]["driver_indices"] = json!([0, 1]),
            2 => p[1]["anchor_mm"] = json!([2, 2]),
            3 => p[1]["mobility"] = json!("grounded"),
            4 => {
                p[1]["driver_indices"] = json!([2, 2]);
                p[1]["position_mm"] = json!([-5, 4]);
            }
            5 => bad["change"]["driver"]["position_mm"] = json!([-5, -7]),
            6 => bad["change"]["driver"]["index"] = json!(2),
            7 => bad["change"]["driver"]["position_mm"] = json!([-10, 0]),
            _ => {
                bad["change"] =
                    json!({"kind":"dimensioned_hole","moves":[{"index":1,"position_mm":[-5,2]}]})
            }
        }
        assert_eq!(
            c.call("assembly_cut_edit_plan", bad)["result"]["isError"],
            true,
            "malformed linked case {i}"
        );
    }
}

#[test]
fn thread_segment_input_guards() {
    let mut c = Client::new();
    for invalid in [json!([]), json!(vec![0; 257])] {
        let mut p: Value =
            serde_json::from_str(include_str!("../validation/threads/Profile.json")).unwrap();
        p["stations_mm"] = invalid;
        assert_eq!(c.call("taper_thread_profile", p)["result"]["isError"], true);
    }
    for i in 0..6 {
        let mut req: Value =
            serde_json::from_str(include_str!("../validation/threads/Metric.json")).unwrap();
        req["source"] = json!({"path":"invalid.iam"});
        req["geometry_version"] = json!("stale");
        match i {
            0 => req["external"]["faces"] = json!([]),
            1 => req["external"]["faces"][0]["face"] = json!(6),
            2 => req["external"]["faces"][0]["exclude_mm"] = json!([0, -1]),
            3 => req["direction"] = json!([0, 0, 0]),
            4 => req["basis"] = json!({"kind":"geometry"}),
            _ => req["basis"] = json!({"kind":"native","pitch_mm":1.}),
        }
        assert_eq!(
            c.call("thread_engagement_segments", req)["result"]["isError"],
            true
        );
    }
}

#[test]
#[ignore = "requires Inventor 2023 design data"]
fn native_taper_profiles_and_rejections() {
    let mut c = Client::new();
    let args = json!({"standard":"NPT","designation":"1/16","stock_mm":24.,"model_diameter":"minor","depth_mm":16.,"tip_deg":118.,"recess":{"kind":"countersink","diameter_mm":12.,"angle_deg":90.}});
    let r = c.ok("taper_hole_profile", args.clone());
    assert_eq!(r["profile"]["segments"].as_array().unwrap().len(), 4);
    assert!((r["profile"]["removed_mm3"].as_f64().unwrap() - 580.2647005).abs() < 1e-6);
    for (key, value) in [
        ("stock_mm", json!(0)),
        ("depth_mm", json!(5)),
        ("tip_deg", json!(181)),
        ("model_diameter", json!("root")),
        (
            "recess",
            json!({"kind":"counterbore","diameter_mm":14,"depth_mm":2}),
        ),
        (
            "recess",
            json!({"kind":"countersink","diameter_mm":22,"angle_deg":90}),
        ),
        ("depth_mm", Value::Null),
        ("standard", json!("ISO Metric profile")),
    ] {
        let mut bad = args.clone();
        bad[key] = value;
        assert_eq!(
            c.call("taper_hole_profile", bad)["result"]["isError"],
            true,
            "{key}"
        );
    }
    let cut = json!({"name":"Blind","participants":["Plate"],"origin_mm":[0,0,0],"direction":[0,0,1],"x_direction":[1,0,0],"depth_mm":5.,
        "profile":{"kind":"drill","centers_mm":[[15,15]],"tap":{"tapered":true,"standard":"NPT","designation":"1/16"}}});
    let r = c.ok("assembly_cut_layout", json!({"cut":cut}));
    assert_eq!(r["can_apply"], false);
    assert!(r["blocked_reason"].as_str().unwrap().contains("shorter"));
    assert_eq!(r["taper_choices"].as_array().unwrap().len(), 4);
}

#[test]
fn assembly_curve_layout() {
    let mut c = Client::new();
    let mut cut = json!({"name":"RouteHole","participants":["Plate"],"origin_mm":[0,0,0],"direction":[0,0,1],"x_direction":[1,0,0],"profile":{"kind":"drill","centers_mm":[[15,15]],"diameter_mm":5},"pattern":{"name":"Route","layout":{"kind":"along_curve","path":{"start_mm":[15,15],"segments":[{"kind":"line","end_mm":[35,15]},{"kind":"arc","center_mm":[35,35],"sweep_deg":90},{"kind":"cubic","control1_mm":[55,55],"control2_mm":[85,34],"end_mm":[97,45]}],"locations":{"kind":"equal","count":6}}},"suppress":[3]}});
    let plan = c.ok("assembly_cut_layout", json!({"cut":cut}));
    let r = &plan["layout"]["route"];
    assert_eq!(r["points_mm"][0], json!([15., 15.]));
    assert_eq!(r["segments"][5], 3);
    assert_eq!(plan["layout"]["elements"][2]["profiles"], json!([]));
    let length = r["length_mm"].as_f64().unwrap();
    for i in 0..6 {
        let d = r["stations_mm"][i].as_f64().unwrap();
        assert!((d - length * (i as f64) / 5.).abs() < 1e-6);
    }
    cut["pattern"]["layout"]["path"]["locations"] =
        json!({"kind":"stations","stations_mm":[20,25,45]});
    let r = c.ok("assembly_cut_layout", json!({"cut":cut}));
    assert_eq!(
        r["layout"]["elements"][1]["centers_world_mm"],
        json!([[35., 15., 0.]])
    );
    for loc in [
        json!({"kind":"pitch","spacing_mm":23,"count":10}),
        json!({"kind":"stations","stations_mm":[20,15]}),
        json!({"kind":"equal","count":1}),
    ] {
        cut["pattern"]["layout"]["path"]["locations"] = loc;
        assert_eq!(
            c.call("assembly_cut_layout", json!({"cut":cut}))["result"]["isError"],
            true
        );
    }
}

#[test]
fn assembly_locator_station_mapping_and_guards() {
    let mut c = Client::new();
    let cases: Value =
        serde_json::from_str(include_str!("../validation/reparent/cases.json")).unwrap();
    let mut args = json!({"points_mm":[[15,15,0],[33,15,0],[45,22,0],[56,31,0],[70,38,0],[97,45,0]],
        "layout":cases["Grow"]["change"]["layout"],"suppress":[2,5]});
    let first = c.ok("assembly_locator_plan", args.clone());
    assert_eq!(first["can_apply"], false);
    let order = &first["locators"]["order"];
    assert_eq!(order["station_to_layout"], json!([1, 7, 2, 3, 4, 8, 5, 6]));
    assert_eq!(order["added"], json!([7, 8]));
    assert_eq!(first["suppress"], json!([4, 7]));
    assert_eq!(first["locators"]["points_mm"][5], json!([97., 45., 0.]));
    args["points_mm"] = first["locators"]["points_mm"].clone();
    args["layout"] = cases["Shrink"]["change"]["layout"].clone();
    args["suppress"] = json!([4]);
    let next = c.ok("assembly_locator_plan", args.clone());
    assert_eq!(
        next["locators"]["order"]["previous_by_layout"],
        json!([1, 2, 4, 6, 8])
    );
    assert_eq!(next["locators"]["order"]["removed"], json!([3, 5, 7]));
    assert_eq!(next["locators"]["points_mm"][4], json!([72., 36., 0.]));
    assert_eq!(next["suppress"], json!([5]));
    for i in 0..11 {
        let mut bad = args.clone();
        match i {
            0 => bad["layout"]["point_sources"] = Value::Null,
            1 => bad["layout"]["point_sources"][2] = json!(2),
            2 => bad["layout"]["point_sources"][2] = json!(9),
            3 => bad["layout"]["point_sources"][0] = json!(0),
            4 => bad["suppress"] = json!([1]),
            5 => bad["suppress"] = json!([2, 3, 4, 5]),
            6 => bad["layout"]["points_mm"][0] = json!([15, 17, 0]),
            7 => bad["layout"]["points_mm"][4] = json!([34, 15, 0]),
            8 => bad["layout"] = json!({"kind":"circular","count":5}),
            9 => bad["layout"]["point_sources"] = json!([1, 0]),
            _ => bad["suppress"] = json!([3, 3]),
        }
        assert_eq!(
            c.call("assembly_locator_plan", bad)["result"]["isError"],
            true,
            "{i}"
        );
    }
}

#[test]
fn exact_component_sweep_knots_guides_and_guards() {
    let mut c = Client::new();
    let cases: Value =
        serde_json::from_str(include_str!("../validation/variants/cases.json")).unwrap();
    let layout = "assembly_sweep_variant_layout";
    for name in ["Exact", "Scaled", "Twist"] {
        let shape = c.ok(layout, json!({"cut":cases[name]}));
        assert_eq!(shape["can_apply"], false);
        assert_eq!(shape["one_feature_per_part"], true);
        assert_eq!(shape["path"]["poles"], 4);
        assert_eq!(shape["path"]["input_segments"], 2);
        assert!((shape["path"]["length_mm"].as_f64().unwrap() - 20.).abs() < 1e-6);
        if name == "Exact" {
            assert!(shape["rail"].is_null())
        } else {
            assert_eq!(shape["rail"]["poles"], 4);
            assert_eq!(shape["rail"]["input_segments"], 2);
        }
    }
    let pair = c.ok(layout, json!({"cut":cases["Pair"]}));
    assert_eq!(pair["path"]["native_chain"], false);
    assert_eq!(pair["path"]["rational"], false);
    assert!(pair["path"]["curve"]["weights"].is_null());
    let mut args = json!({"cut":cases["Bends"]});
    let shape = c.ok(layout, args.clone());
    assert_eq!(shape["path"]["rational"], true);
    assert_eq!(shape["path"]["native_chain"], true);
    args["cut"]["profile"]["segments"] =
        json!([{"kind":"arc","radius_mm":11.,"angle_deg":-150.,"bend_plane_deg":90.}]);
    let arc = c.ok(layout, args.clone());
    assert_eq!(arc["path"]["rational"], true);
    let t = arc["path"]["curve"]["poles_mm"]
        .as_array()
        .unwrap()
        .last()
        .unwrap();
    assert!((t[0].as_f64().unwrap() - (15. - 11. * (1. + 3_f64.sqrt() / 2.))).abs() < 1e-6);
    assert!((t[2].as_f64().unwrap() - 9.5).abs() < 1e-6);
    for i in 0..5 {
        let mut bad = json!({"cut":cases["Exact"]});
        match i {
            0 => bad["cut"]["profile"]["split_features"] = json!(true),
            1 => bad["cut"]["profile"]["biarc_tolerance_mm"] = json!(0.1),
            2 => bad["cut"]["participants"] = json!([["machine", "Stock:1"]]),
            3 => bad["cut"]["profile"]["segments"][1]["control_mm"][0] = json!([4., 2., 8.]),
            _ => bad["cut"]["direction"] = json!([1, 0, 0]),
        }
        assert_eq!(c.call(layout, bad)["result"]["isError"], true);
    }
}

#[test]
fn existing_sweep_route_resizes_in_place() {
    let mut c = Client::new();
    let plan = "assembly_cut_edit_plan";
    let changes: Value =
        serde_json::from_str(include_str!("../validation/route/changes.json")).unwrap();
    let rebuilt: Value =
        serde_json::from_str(include_str!("../validation/edit/rebuilt/verified.json")).unwrap();
    let mut state = rebuilt["state"].clone();
    let r = 5_f64 / 2_f64.sqrt();
    state["definition"]["path"][1]["arc_mid_mm"] = json!([70., 45. - r, 12. - r]);
    let input = json!({"source":{"kind":"snapshot","state":state},"change":changes["Resize"]});
    let result = c.ok(plan, input.clone());
    let new = &result["proposed"]["definition"]["path"];
    assert_eq!(result["can_apply"], false);
    assert_eq!(result["effects"]["keeps_feature"], true);
    assert_eq!(
        new[1]["reference_hash"],
        state["definition"]["path"][1]["reference_hash"]
    );
    assert!((new[1]["length_mm"].as_f64().unwrap() - std::f64::consts::TAU).abs() < 1e-7);
    assert!((new[2]["to_mm"][1].as_f64().unwrap() - 43. - 4. * 3_f64.sqrt()).abs() < 1e-7);
    assert!((new[2]["to_mm"][2].as_f64().unwrap() - 9. + 3. * 3_f64.sqrt()).abs() < 1e-7);
    for i in 0..9 {
        let mut bad = input.clone();
        match i {
            0 => bad["change"]["path"] = json!([]),
            1 => bad["change"]["path"][0]["segment"] = json!(0),
            2 => bad["change"]["path"][0]["radius_mm"] = json!(5.),
            3 => bad["change"]["path"][1]["angle_deg"] = json!(360.),
            4 => bad["change"]["path"][1]["radius_mm"] = json!(-0.5),
            5 => bad["change"]["path"][1]["segment"] = json!(1),
            6 => bad["source"]["state"]["definition"]["path"][1]["arc_mid_mm"] = Value::Null,
            7 => {
                bad["source"]["state"]["definition"]["path"][1]["arc_mid_mm"] = json!([70, 43, 12])
            }
            _ => bad["change"]["guide"] = json!([{"segment":1,"length_mm":2}]),
        }
        assert_eq!(c.call(plan, bad)["result"]["isError"], true, "{i}");
    }
}

#[test]
fn driven_turn_preview_rotates_the_actual_tail_and_preserves_the_analytic_radius() {
    let mut c = Client::new();
    let saved: Value =
        serde_json::from_str(include_str!("../validation/edit/rebuilt/verified.json")).unwrap();
    let mut state = saved["state"].clone();
    let q = 5_f64 / 2_f64.sqrt();
    state["definition"]["path"][1]["arc_mid_mm"] = json!([70., 45. - q, 12. - q]);
    for (deg, radius) in [(60_f64, 5.), (110., 3.), (90., 2.), (24., 5.)] {
        let edit = if radius == 5. {
            json!({"segment":2,"angle_deg":deg})
        } else {
            json!({"segment":2,"angle_deg":deg,"radius_mm":radius})
        };
        let req = json!({"source":{"kind":"snapshot","state":state},
            "change":{"kind":"sweep_route","path":[edit]}});
        let result = c.ok("assembly_cut_edit_plan", req);
        assert_eq!(result["can_apply"], false);
        let path = &result["proposed"]["definition"]["path"];
        let theta = deg.to_radians();
        let (s, co) = theta.sin_cos();
        let y = 40. + radius * (1. - co);
        let z = 12. - radius * s;
        for (key, expected) in [
            (&path[1]["to_mm"], [70., y, z]),
            (
                &path[1]["arc_mid_mm"],
                [
                    70.,
                    40. + radius * (1. - (theta / 2.).cos()),
                    12. - radius * (theta / 2.).sin(),
                ],
            ),
            (&path[2]["to_mm"], [70., y + 7. * s, z - 7. * co]),
        ] {
            for j in 0..3 {
                assert!((key[j].as_f64().unwrap() - expected[j]).abs() < 1e-7);
            }
        }
        assert!((path[1]["length_mm"].as_f64().unwrap() - radius * theta).abs() < 1e-7);
        for i in 0..3 {
            assert_eq!(
                path[i]["reference_hash"],
                state["definition"]["path"][i]["reference_hash"]
            );
        }
    }
    for bad in [
        json!([{"segment":2,"angle_deg":60},{"segment":2,"radius_mm":3}]),
        json!([{"segment":3,"angle_deg":110}]),
        json!([{"segment":2,"angle_deg":0}]),
        json!([{"segment":2,"angle_deg":90}]),
    ] {
        let req = json!({"source":{"kind":"snapshot","state":state},
            "change":{"kind":"sweep_route","path":bad}});
        assert_eq!(
            c.call("assembly_cut_edit_plan", req)["result"]["isError"],
            true
        );
    }
}

#[test]
fn sweep_bend_preview_keeps_angle_and_carries_the_exit_without_rotating_it() {
    let mut c = Client::new();
    let restored: Value =
        serde_json::from_str(include_str!("../validation/edit/rebuilt/verified.json")).unwrap();
    let mut state = restored["state"].clone();
    let r = 5_f64 / 2_f64.sqrt();
    state["definition"]["path"][1]["arc_mid_mm"] = json!([70., 45. - r, 12. - r]);
    let input = json!({"source":{"kind":"snapshot","state":state},
        "change":{"kind":"sweep_route","path":[{"segment":3,"length_mm":9.},
            {"segment":2,"radius_mm":3.},{"segment":1,"length_mm":6.}]}});
    let out = c.ok("assembly_cut_edit_plan", input);
    assert_eq!(out["can_apply"], false);
    let path = &out["proposed"]["definition"]["path"];
    for (i, to) in [[70., 40., 14.], [70., 43., 11.], [70., 52., 11.]]
        .iter()
        .enumerate()
    {
        assert_eq!(
            path[i]["reference_hash"],
            state["definition"]["path"][i]["reference_hash"]
        );
        for (k, v) in to.iter().enumerate() {
            assert!((path[i]["to_mm"][k].as_f64().unwrap() - v).abs() < 1e-7);
        }
    }
    assert!(
        (path[1]["length_mm"].as_f64().unwrap() - 3. * std::f64::consts::FRAC_PI_2).abs() < 1e-7
    );
}

#[test]
fn assembly_spline_shape_edits() {
    let mut c = Client::new();
    let plan = "assembly_cut_edit_plan";
    let changes: Value =
        serde_json::from_str(include_str!("../validation/spline_edit/changes.json")).unwrap();
    let spline = |control: bool| {
        let y = if control { 34 } else { 33 };
        let k = if control {
            "control_point_spline"
        } else {
            "fixed_spline"
        };
        json!({"source":{"sketch":k,"curve":k,"index":1},
        "from_mm":[72,y,5],"to_mm":[72,y+4,23],"length_mm":18.522542070599105,
        "nurbs":{"order":4,"poles_mm":[[72,y,5],[72,y,11],[72,y+4,17],[72,y+4,23]],
        "knots":[0,0,0,0,1,1,1,1],"weights":[1,1,1,1],"plane_normal":[1,0,0]}})
    };
    let original = json!({"target":{"name":"BlendPass","kind":"sweep"},"participants":["Stock:1"],
         "definition":{"kind":"sweep","path":[spline(false)],"guide":[spline(true)]}});
    let req = json!({"source":{"kind":"snapshot","state":original},"change":changes["Paired"]});
    let out = c.ok(plan, req.clone());
    assert_eq!(out["can_apply"], false);
    assert_eq!(out["effects"]["keeps_endpoints"], true);
    let paired = &out["proposed"];
    for name in ["path", "guide"] {
        let leg = &paired["definition"][name][0];
        assert_eq!(leg["nurbs"]["poles_mm"][1][2], 13.);
        assert_eq!(leg["nurbs"]["poles_mm"][2][2], 15.);
        assert_eq!(
            leg["from_mm"],
            out["state"]["definition"][name][0]["from_mm"]
        );
        assert!((leg["length_mm"].as_f64().unwrap() - 18.57787764130934).abs() < 1e-8);
    }
    let refined = c.ok(
        plan,
        json!({"source":{"kind":"snapshot","state":paired},"change":changes["Refine"]}),
    );
    let data = &refined["proposed"]["definition"];
    assert_eq!(data["guide"], paired["definition"]["guide"]);
    let geom = &data["path"][0]["nurbs"];
    assert_eq!(geom["weights"][2], 1.0);
    assert_eq!(geom["poles_mm"].as_array().unwrap().len(), 5);
    assert_eq!(geom["knots"][4], 0.5);
    let insertion = json!({"kind":"sweep_spline","path":[{"segment":1,"edits":[{"kind":"insert_knot","value":0.4}]}]});
    let same = c.ok(
        plan,
        json!({"source":{"kind":"snapshot","state":original},"change":insertion}),
    );
    assert!(same["effects"]["path"]["delta_mm"].as_f64().unwrap().abs() < 1e-9);
    assert_eq!(
        same["effects"]["path"]["segments"][0]["pole_count_after"],
        5
    );
    for i in 0..16 {
        let mut bad = req.clone();
        match i {
            0 => bad["change"]["path"][0]["edits"][0]["point_mm"][0] = json!(71),
            1 => bad["change"]["path"][0]["edits"][0]["point_mm"][1] = json!(34),
            2 => bad["change"]["path"][0]["edits"][0]["index"] = json!(1),
            3 => {
                bad["change"]["guide"][0]["edits"] =
                    json!([{"kind":"set_weight","index":2,"weight":2}])
            }
            4 => bad["change"]["path"][0]["segment"] = json!(0),
            5 => bad["change"]["path"][0]["edits"] = json!([]),
            6 => bad["source"]["state"]["definition"]["path"][0]["nurbs"] = Value::Null,
            7 => bad["change"]["guide"][0]["edits"][0]["index"] = json!(9),
            8 => bad["source"]["state"]["definition"]["path"][0]["nurbs"]["weights"][0] = json!(0),
            9 => bad["source"]["state"]["definition"]["path"][0]["length_mm"] = json!(20),
            10 => {
                bad["change"]["path"] =
                    json!([changes["Paired"]["path"][0], changes["Paired"]["path"][0]])
            }
            11 => bad["change"]["path"][0]["edits"] = json!([{"kind":"insert_knot","value":1}]),
            12 => {
                bad["source"]["state"]["definition"]["guide"][0]["source"]["occurrence"] =
                    json!("Stock:1")
            }
            13 => {
                bad["source"]["state"]["definition"]["path"][0]["nurbs"]["plane_normal"] =
                    json!([0, 0, 0])
            }
            14 => bad["change"]["path"][0]["edits"][0]["point_mm"] = json!([0, 1]),
            _ => bad["change"] = json!({"kind":"sweep_spline"}),
        }
        assert_eq!(c.call(plan, bad)["result"]["isError"], true, "{i}");
    }
}

#[test]
fn fixed_spline_polynomial_is_explicit_and_bounded() {
    let mut c = Client::new();
    let plan = "assembly_cut_edit_plan";
    let cases: Value =
        serde_json::from_str(include_str!("../validation/spline_edit/changes.json")).unwrap();
    let initial: Value =
        serde_json::from_str(include_str!("../validation/spline_edit/initial.json")).unwrap();
    let run = |c: &mut Client, state: &Value, change: &Value| {
        c.ok(
            plan,
            json!({"source":{"kind":"snapshot","state":state},"change":change}),
        )
    };
    let origin = &initial["state"];
    let exact = run(&mut c, origin, &cases["Exact"]);
    assert_eq!(exact["effects"]["path"]["requires_native_weights"], true);
    let refined = run(&mut c, origin, &cases["Refine"]);
    let fixed = run(&mut c, &refined["proposed"], &cases["Weighted"]);
    let e = &fixed["effects"]["path"];
    assert_eq!(e["requires_native_weights"], false);
    let cert = &e["segments"][0]["polynomial"];
    let bound = cert["bound_mm"].as_f64().unwrap();
    assert!(bound > 0. && bound <= 0.01);
    assert!(
        cert["comparison"]["max_sample_displacement_mm"]
            .as_f64()
            .unwrap()
            <= bound
    );
    assert_eq!(cert["target"]["weights"][2], 1.15);
    let s = &fixed["proposed"]["definition"]["path"][0]["nurbs"];
    assert!(s["poles_mm"].as_array().unwrap().len() > 5);
    assert!(
        s["weights"]
            .as_array()
            .unwrap()
            .iter()
            .all(|x| x.as_f64() == Some(1.))
    );
    let mut bad = cases["Weighted"].clone();
    bad["path"][0]["polynomial_tolerance_mm"] = json!(0.);
    assert_eq!(
        c.call(
            plan,
            json!({"source":{"kind":"snapshot","state":refined["proposed"]},"change":bad})
        )["result"]["isError"],
        true
    );
}

#[test]
fn cross_axis_hole_dimension_order_and_intermediate_positions() {
    let mut c = Client::new();
    let input: Value =
        serde_json::from_str(include_str!("../validation/formula/coupled.json")).unwrap();
    let out = c.ok("assembly_cut_edit_plan", input.clone());
    assert_eq!(out["can_apply"], false);
    assert!(out.get("fingerprint").is_none());
    assert_eq!(
        out["effects"]["evaluation_order"],
        json!(["d10", "d13", "d11", "d12"])
    );
    assert_eq!(
        out["effects"]["steps"][0]["moves"][1]["to_mm"],
        json!([8.75, 0.])
    );
    let pts = &out["proposed"]["definition"]["centers"];
    assert_eq!(pts[0]["position_mm"], json!([-2., 3.]));
    assert_eq!(pts[1]["position_mm"], json!([5.75, -2.]));
    assert_eq!(
        pts[0]["xy_parameters"],
        input["source"]["state"]["definition"]["centers"][0]["xy_parameters"]
    );
    let mut bad = input.clone();
    bad["change"]["writes"][0]["axis"] = json!("y");
    assert_eq!(
        c.call("assembly_cut_edit_plan", bad)["result"]["isError"],
        true
    );
    let mut reversed = input;
    reversed["change"]["writes"]
        .as_array_mut()
        .unwrap()
        .reverse();
    let other = c.ok("assembly_cut_edit_plan", reversed);
    assert_ne!(out["effects"]["steps"], other["effects"]["steps"]);
    assert_eq!(out["proposed"], other["proposed"]);
}

#[test]
fn hole_dimensions_reject_invalid_graph_or_write() {
    let mut c = Client::new();
    let input: Value =
        serde_json::from_str(include_str!("../validation/formula/chain.json")).unwrap();
    let result = c.ok("assembly_cut_edit_plan", input.clone());
    assert_eq!(
        result["proposed"]["definition"]["centers"][1]["position_mm"],
        json!([5., -0.75])
    );
    let diagonal: Value =
        serde_json::from_str(include_str!("../validation/formula/diagonal.json")).unwrap();
    let out = c.ok("assembly_cut_edit_plan", diagonal);
    let x = out["proposed"]["definition"]["centers"][1]["position_mm"][0]
        .as_f64()
        .unwrap();
    assert!((x - (9f64.hypot(15.) - 8.)).abs() < 1e-9);
    for i in 0..12 {
        let mut bad = input.clone();
        let xy = &mut bad["source"]["state"]["definition"]["centers"];
        match i {
            0 => xy[0]["xy_parameters"][0]["expression"] = json!("d12-11 mm"),
            1 => xy[1]["xy_parameters"][0]["expression"] = json!("d11+outside"),
            2 => xy[0]["xy_parameters"][0]["name"] = json!("d11"),
            3 => xy[1]["xy_parameters"][0]["expression"] = json!("d11+2 ul"),
            4 => xy[0]["position_mm"][0] = json!(5.),
            5 => xy[1]["driver_indices"] = json!([1, 1]),
            6 => xy[0]["xy_parameters"] = Value::Null,
            7 => bad["change"]["writes"][0]["index"] = json!(2),
            8 => bad["change"]["writes"][0]["distance_mm"] = json!(-3.),
            9 => bad["change"]["writes"][0]["axis"] = json!("y"),
            10 => bad["change"]["writes"] = json!([]),
            _ => bad["change"]["writes"][0]["index"] = json!(0),
        }
        assert_eq!(
            c.call("assembly_cut_edit_plan", bad)["result"]["isError"],
            true,
            "{i}"
        );
    }
}

#[test]
fn shared_hole_parameter_chain() {
    let mut c = Client::new();
    let plan = "assembly_cut_edit_plan";
    let input: Value =
        serde_json::from_str(include_str!("../validation/user_holes/coupled.json")).unwrap();
    let out = c.ok(plan, input.clone());
    assert_eq!(out["can_apply"], false);
    assert!(out.get("fingerprint").is_none());
    assert_eq!(out["effects"]["steps"].as_array().unwrap().len(), 2);
    let xy = &out["proposed"]["definition"]["centers"];
    for (i, [x, y]) in [[-2., 3.], [5.75, -2.]].into_iter().enumerate() {
        let p = &xy[i]["position_mm"];
        assert!(
            (p[0].as_f64().unwrap() - x).abs() < 1e-8 && (p[1].as_f64().unwrap() - y).abs() < 1e-8
        );
        assert_eq!(
            xy[i]["xy_parameters"],
            input["source"]["state"]["definition"]["centers"][i]["xy_parameters"]
        );
    }
    let params = &out["proposed"]["definition"]["user_parameters"];
    assert_eq!(params[1]["expression"], "MCP_Span / 2 ul");
    assert_eq!(params[1]["value_mm"], 8.0);
    let mut reversed = input.clone();
    reversed["change"]["writes"]
        .as_array_mut()
        .unwrap()
        .reverse();
    let other = c.ok(plan, reversed);
    assert_ne!(out["effects"]["steps"], other["effects"]["steps"]);
    assert_eq!(out["proposed"], other["proposed"]);
    for name in ["MCP_Half", "d10", "MCP_Gap", "MCP_Outside"] {
        let mut request = input.clone();
        request["change"]["writes"][0]["name"] = json!(name);
        assert_eq!(c.call(plan, request)["result"]["isError"], true);
    }
    let mut extra = input;
    extra["source"]["state"]["definition"]["user_parameters"]
        .as_array_mut()
        .unwrap()
        .push(json!({"name":"MCP_Unrelated","value_mm":10.0}));
    extra["change"]["writes"][0]["name"] = json!("MCP_Unrelated");
    assert_eq!(c.call(plan, extra)["result"]["isError"], true);
}

fn two_hole_sketches() -> Value {
    let group = |name: &str, x: f64, xd: &str, yd: &str, expr: Option<&str>| {
        json!({
            "name":name,"sketch":format!("Place {name}"),"participants":["Stock:1"],"diameter_mm":4.0,
            "frame":{"origin_mm":[0,0,0],"x_axis":[1,0,0],"y_axis":[0,1,0]},
            "centers":[{"mobility":"linked","anchor_mm":[0,0],"position_mm":[x,3.0],
             "xy_parameters":[{"name":xd,"expression":expr},{"name":yd,"expression":null}]}]
        })
    };
    json!({"source":{"kind":"snapshot","state":{"groups":[
        group("Locator",5.0,"d10","d11",None),group("Follower",11.0,"d12","d13",Some("d10 + 6 mm"))
    ]}},"writes":[{"name":"d10","value_mm":7.0}]})
}
#[test]
fn hole_groups_use_one_graph_for_literal_xy_and_two_independent_sketches() {
    let mut c = Client::new();
    let input = two_hole_sketches();
    let plan = "assembly_hole_groups_plan";
    let out = c.ok(plan, input.clone());
    assert_eq!(out["can_apply"], false);
    assert!(out.get("fingerprint").is_none());
    assert_eq!(
        out["effects"]["steps"][0]["moves"]
            .as_array()
            .unwrap()
            .len(),
        2
    );
    let groups = &out["proposed"]["groups"];
    assert_eq!(groups[0]["centers"][0]["position_mm"], json!([7.0, 3.0]));
    assert_eq!(groups[1]["centers"][0]["position_mm"], json!([13.0, 3.0]));
    assert_eq!(
        groups[1]["centers"][0]["xy_parameters"][0]["expression"],
        "d10 + 6 mm"
    );
    let mut flipped = input.clone();
    flipped["source"]["state"]["groups"]
        .as_array_mut()
        .unwrap()
        .reverse();
    assert_eq!(c.ok(plan, flipped)["proposed"]["groups"][0], groups[1]);
    let mut bad = input.clone();
    bad["writes"][0]["name"] = json!("d12");
    assert_eq!(c.call(plan, bad)["result"]["isError"], true);
    let mut bad = input;
    bad["source"]["state"]["groups"][0]["centers"][0]["xy_parameters"][0]["expression"] =
        json!("d12 - 6 mm");
    assert_eq!(c.call(plan, bad)["result"]["isError"], true);
}
#[test]
fn hole_groups_check_transient_contact_in_assembly_coordinates() {
    let mut c = Client::new();
    let plan = "assembly_hole_groups_plan";
    let mut q = two_hole_sketches();
    // The second point is at (3,5) in local axes and (11,3) in assembly XY.
    let b = &mut q["source"]["state"]["groups"][1];
    b["frame"] = json!({"origin_mm":[16,0,0],"x_axis":[0,1,0],"y_axis":[-1,0,0]});
    b["centers"][0]["xy_parameters"][0]["expression"] = Value::Null;
    b["centers"][0]["position_mm"] = json!([3.0, 5.0]);
    q["writes"] = json!([{"name":"d10","value_mm":7},{"name":"d11","value_mm":10}]);
    assert_eq!(c.call(plan, q.clone())["result"]["isError"], true);
    let mut separate = q.clone();
    separate["source"]["state"]["groups"][1]["participants"] = json!(["Stock:2"]);
    c.ok(plan, separate);
    q["writes"].as_array_mut().unwrap().reverse();
    let result = c.ok(plan, q.clone());
    assert_eq!(
        result["effects"]["steps"][1]["moves"][0]["to_world_mm"],
        json!([7.0, 10.0, 0.0])
    );
    q["source"]["state"]["groups"][1]["frame"]["y_axis"] = json!([0, 1, 0]);
    assert_eq!(c.call(plan, q)["result"]["isError"], true);
}

#[test]
fn cad33_extensions_preserve_read_only_plans_and_finite_bore_depths() {
    let mut c = Client::new();
    let tools = c.request("tools/list", json!({}));
    for (name, field) in [
        ("assembly_hole_clearance", "bore_snapshot"),
        ("assembly_hole_clearance", "active_bores"),
        ("assembly_cut_plan", "nearest_section"),
        ("assembly_pattern_edit_plan", "inner_suppress"),
        ("assembly_pattern_edit_plan", "inner_kind"),
        ("assembly_path_frames", "fixed_weights"),
    ] {
        let tool = tools["result"]["tools"]
            .as_array()
            .unwrap()
            .iter()
            .find(|t| t["name"] == format!("inventor_{name}"))
            .unwrap();
        assert_eq!(tool["annotations"]["readOnlyHint"], true);
        assert!(tool["inputSchema"].to_string().contains(field));
    }
    let tool = "assembly_hole_clearance";
    let bore = |feature: &str, center: [f64; 3], normal: [f64; 3]| {
        json!({"opening":{"feature":feature,"center_index":1,"center_mm":center,
            "normal":normal,"participants":["Plate"],"outer_diameter_mm":6.},
            "diameter_mm":6.,"depth_mm":20.})
    };
    let a = bore("Axial", [0., 0., -10.], [0., 0., 1.]);
    let b = bore("Cross", [8., 0., 0.], [1., 0., 0.]);
    let mut query = json!({"source":{"kind":"bore_snapshot","bores":[a,b]}});
    let clear = c.ok(tool, query.clone());
    assert_eq!(clear["tested_pairs"], 1);
    assert_eq!(clear["conflicts"], 0);
    let nearest = &clear["nearest"];
    assert!(nearest["gap_lower_mm"].as_f64().unwrap() > 4.99999);
    assert!(nearest["gap_upper_mm"].as_f64().unwrap() < 5.00001);
    query["source"]["bores"][1]["opening"]["normal"] = json!([-1., 0., 0.]);
    assert_eq!(c.ok(tool, query.clone())["conflicts"], 1);
    query["source"]["bores"][0]["depth_mm"] = json!(0.);
    assert_eq!(c.call(tool, query)["result"]["isError"], true);
}

#[test]
fn assembly_clearance_respects_native_copies_planes_and_participants() {
    let mut c = Client::new();
    let tool = "assembly_hole_clearance";
    let a = json!({"feature":"GridHole","center_index":1,
        "center_mm":[120.,51.,0.],"normal":[0.,0.,1.],"outer_diameter_mm":9.,
        "participants":[["Cell:1","Plate"]]});
    let mut b = a.clone();
    b["center_mm"] = json!([120., 60., 0.]);
    b["pattern"] = json!({"name":"Grid","element":5});
    b["outer_diameter_mm"] = json!(8.);
    b["normal"] = json!([0., 0., -1.]);
    let mut offset = a.clone();
    offset["feature"] = json!("OtherPlane");
    offset["center_mm"] = json!([120., 51., 0.1]);
    let mut unrelated = a.clone();
    unrelated["feature"] = json!("OtherBranch");
    unrelated["participants"] = json!([["Cell:2", "Plate"]]);
    let mut input = json!({"source":{"kind":"snapshot","holes":[a,b,offset,unrelated]}});
    let clear = c.ok(tool, input.clone());
    assert_eq!(clear["tested_pairs"], 1);
    assert_eq!(clear["minimum_gap_mm"], 0.5);
    assert_eq!(clear["can_apply"], false);
    assert_eq!(clear["conflicts"], 0);
    input["minimum_web_mm"] = json!(0.5);
    let limited = c.ok(tool, input.clone());
    assert_eq!(limited["conflicts"], 1);
    assert_eq!(limited["nearest"]["first"], 1);
    assert_eq!(limited["nearest"]["second"], 2);
    input["source"]["holes"][0]["center_mm"] = json!([120., 58., 0.]);
    let hit = c.ok(tool, input.clone());
    assert_eq!(hit["violations"][0]["gap_mm"], -6.5);
    input["source"]["holes"][1]["pattern"]["element"] = json!(1);
    assert_eq!(c.call(tool, input)["result"]["isError"], true);
}

#[test]
fn assembly_clearance_keeps_worst_conflicts_even_when_truncated() {
    let mut c = Client::new();
    let holes = (1..=14)
        .map(|index| {
            json!({
                "feature":"Multi", "center_index":index,
                "center_mm":[index as f64,0.,0.],"normal":[0.,0.,1.],
                "outer_diameter_mm":if index>=13 {22.}else{14.},"participants":["Plate"]
            })
        })
        .collect::<Vec<_>>();
    let tool = "assembly_hole_clearance";
    let mut input = json!({"source":{"kind":"snapshot","holes":holes}});
    let out = c.ok(tool, input.clone());
    assert_eq!(out["conflicts"], 91);
    assert_eq!(out["truncated"], true);
    assert_eq!(out["violations"].as_array().unwrap().len(), 64);
    assert_eq!(out["violations"][0], out["nearest"]);
    assert_eq!(out["nearest"]["gap_mm"], -21.0);
    for bad in [json!([0., 0., 0.]), json!([1., 1., 0.])] {
        input["source"]["holes"][0]["normal"] = bad;
        assert_eq!(c.call(tool, input.clone())["result"]["isError"], true);
    }
}

#[test]
fn assembly_path_frames_anchor_offset_arc_and_refuse_a_corner() {
    let mut c = Client::new();
    let tool = "assembly_path_frames";
    let mut args = json!({"source":{"kind":"route","origin_mm":[10,20,30],"direction":[1,0,0],"x_direction":[0,1,0],
        "path":{"start_mm":[4,2],"segments":[{"kind":"arc","center_mm":[2,2],"sweep_deg":-90}],"locations":{"kind":"equal","count":3}}}});
    let r = c.ok(tool, args.clone());
    assert_eq!(r["can_apply"], false);
    assert_eq!(r["frames"][0]["center_mm"], json!([10., 20., 30.]));
    assert_eq!(r["frames"][2]["center_mm"], json!([10., 18., 28.]));
    assert_eq!(r["frames"][0]["matrix"][2][0], -1.);
    assert_eq!(r["frames"][2]["rotation_deg"], -90.);
    args["source"]["path"]["segments"] =
        json!([{"kind":"line","end_mm":[6,2]},{"kind":"line","end_mm":[6,4]}]);
    assert_eq!(c.call(tool, args)["result"]["isError"], true);
}

#[test]
fn spline_guide_placement_reverses_station_order_and_tangents() {
    let mut c = Client::new();
    let request = |a: [i32; 2], u: [i32; 2], v: [i32; 2], b: [i32; 2]| {
        json!({"source":{"kind":"route",
        "origin_mm":[a[0],a[1],0],"direction":[0,0,1],"x_direction":[1,0,0],
        "path":{"start_mm":a,"segments":[{"kind":"cubic","control1_mm":u,
        "control2_mm":v,"end_mm":b}],"locations":{"kind":"equal","count":7}}}})
    };
    for (k, mm) in [(0, 398.083029764), (120, 395.608625344)] {
        let [a, u, v, b] = [[300, 0], [420, k], [480, 240], [600, 240]];
        let forward = c.ok("assembly_path_frames", request(a, u, v, b));
        let reverse = c.ok("assembly_path_frames", request(b, v, u, a));
        for r in [&forward, &reverse] {
            let total = r["sample"]["length_mm"].as_f64().unwrap();
            assert!((total - mm).abs() < 1e-6);
        }
        for i in 0..7 {
            for (field, sign) in [
                ("center_mm", 1.),
                ("tangent", -1.),
                ("side", -1.),
                ("normal", 1.),
            ] {
                for j in 0..3 {
                    let p = forward["frames"][i][field][j].as_f64().unwrap();
                    let q = reverse["frames"][6 - i][field][j].as_f64().unwrap();
                    assert!((p - sign * q).abs() < 1e-6, "{i} {j} {field}");
                }
            }
        }
    }
}

#[test]
fn helical_placement_stations_are_three_dimensional() {
    let mut c = Client::new();
    let mut args = json!({"source":{"kind":"helix","axis_origin_mm":[1,2,3],"direction":[0,0,1],"x_direction":[1,0,0],
        "radius_mm":10,"height_mm":-30,"sweep_deg":720,"locations":{"kind":"equal","count":5}}});
    let v = c.ok("assembly_path_frames", args.clone());
    assert_eq!(v["kind"], "helix");
    assert_eq!(v["origin_mm"], json!([11., 2., 3.]));
    assert_eq!(v["sample"]["angles_deg"][4], 720.);
    assert_eq!(v["frames"][4]["center_mm"][2], -27.);
    assert_eq!(v["frames"][4]["matrix"][2][3], -27.);
    assert!(v["frames"][0]["tangent"][2].as_f64().unwrap() < 0.);
    args["source"]["height_mm"] = json!(0);
    assert_eq!(
        c.call("assembly_path_frames", args)["result"]["isError"],
        true
    );
}

#[test]
fn assembly_datum_and_hole_sync_reject_invalid_requests_before_connecting() {
    let mut c = Client::new();
    let datum = "assembly_datums";
    let mut reject = |tool: &str, params: Value| {
        let r = c.call(tool, params);
        assert_eq!(r["result"]["isError"], true, "{r}");
        assert!(
            r["result"]["content"][0]["text"]
                .as_str()
                .unwrap()
                .contains("deserialize parameters"),
            "{r}"
        );
    };
    for args in [
        json!({"document_id":"X","kind":"axis"}),
        json!({"document_id":"X","kind":"line","path":[]}),
        json!({"document_id":"X","kind":"plane","path":"Rail-A/Slide"}),
        json!({"document_id":"X","kind":"point","path":[],"offset":-1}),
        json!({"document_id":"X","kind":"plane","path":[],"apply":true}),
    ] {
        reject(datum, args);
    }
    let args = json!({"document_id":"X","sync":{
        "features":["Locator","Follower"],"occurrence":"Stock:1",
        "bindings":[{"source":"MasterSpan","target":"MCP_Span"}]
    }});
    // A caller must use a reviewed fingerprint. Values cannot be supplied
    // in place of native source parameters.
    reject("assembly_hole_group_sync", args.clone());
    reject("assembly_hole_group_sync_trial", args.clone());
    let mut injected = args;
    injected["sync"]["bindings"][0]["value_mm"] = json!(99.0);
    reject("assembly_hole_group_sync_plan", injected.clone());
    injected["fingerprint"] = json!("stale");
    reject("assembly_hole_group_sync", injected);
}

#[test]
fn cad34_recording_and_recovery_have_explicit_targets() {
    let mut c = Client::new();
    let listed = c.request("tools/list", json!({}));
    let all = listed["result"]["tools"].as_array().unwrap();
    for (name, fields, read_only, destructive) in [
        ("design_group_plan", &["documents"][..], true, false),
        (
            "design_group_sync",
            &["documents", "fingerprint", "run_id"][..],
            false,
            true,
        ),
        (
            "snapshot_models",
            &["documents", "run_id"][..],
            false,
            false,
        ),
        (
            "design_recovery_plan",
            &["action", "targets", "run_id", "manifest_sha256"][..],
            true,
            false,
        ),
        (
            "design_recover",
            &["review", "fingerprint"][..],
            false,
            true,
        ),
        (
            "gesture_start",
            &["document_id", "geometry_version"][..],
            false,
            false,
        ),
        ("gesture_status", &[][..], true, false),
        ("gesture_stop", &["recording_id"][..], false, false),
        (
            "gesture_replay",
            &["document_id", "geometry_version", "path", "sha256"][..],
            false,
            false,
        ),
    ] {
        let t = all
            .iter()
            .find(|t| t["name"] == format!("inventor_{name}"))
            .unwrap();
        assert_eq!(t["annotations"]["readOnlyHint"] == true, read_only);
        assert_eq!(t["annotations"]["destructiveHint"] == true, destructive);
        if !fields.is_empty() {
            let schema = &t["inputSchema"];
            assert_eq!(schema["additionalProperties"], false);
            let required = schema["required"].as_array().unwrap();
            assert_eq!(required.len(), fields.len());
            for f in fields {
                assert!(required.contains(&json!(f)));
            }
        }
    }
    assert_eq!(
        c.ok("gesture_status", json!({})),
        json!({"running":false,"phase":"idle"})
    );
    assert_eq!(
        c.call("gesture_stop", json!({"recording_id":"not-running"}))["result"]["isError"],
        true
    );
    for (name, wrong) in [
        ("design_group_sync", json!({"run_id":"Demo","documents":[]})),
        (
            "design_group_plan",
            json!({"documents":[{"document_id":"a","material":{"asset":"Steel","override_all":true}}]}),
        ),
        (
            "design_recover",
            json!({"review":{"run_id":"Demo","action":"resume","manifest_sha256":"x"},"fingerprint":"x"}),
        ),
        (
            "gesture_replay",
            json!({"document_id":"a","geometry_version":"test","path":"camera.json","validate_only":true}),
        ),
        (
            "gesture_start",
            json!({"document_id":"a","geometry_version":"test","record_keyboard":true}),
        ),
    ] {
        let r = c.call(name, wrong);
        assert!(
            r.get("error").is_some() || r["result"]["isError"] == true,
            "{r}"
        );
    }
}

#[test]
fn ipt_previews_keep_commit_separate_and_reject_ambiguous_inputs() {
    let mut c = Client::new();
    let listed = c.request("tools/list", json!({}));
    let tools = listed["result"]["tools"].as_array().unwrap();
    for (name, read_only) in [
        ("cage_control", true),
        ("cage_repair", true),
        ("cage_redefine", false),
        ("rolled_sheet", false),
        ("body_extrema", true),
        ("sketch_motion_plan", true),
        ("blend_limit", false),
        ("fillet_extrema", true),
        ("fillet_trace", true),
        ("surface_rebuild_plan", true),
        ("freeform_mid_plan", true),
        ("seam_coverage", true),
        ("fit_stations_apply", false),
        ("fit_stations_review", false),
        ("fit_handle_driver", false),
        ("watch_fit_stations", false),
        ("fit_ellipse_contacts", true),
        ("native_forms", false),
        ("watch_rule_fillet", false),
        ("rule_watch_status", true),
        ("stop_rule_watch", false),
        ("mesh_heal", false),
        ("control_frame", false),
        ("import_frame", true),
        ("fillet_envelope", true),
        ("fillet_branches", true),
        ("move_fit_pivot", false),
        ("rebind_extrusion", false),
        ("reflow_path_text", false),
        ("reshape_control", false),
    ] {
        let tool = tools
            .iter()
            .find(|row| row["name"] == format!("inventor_{name}"))
            .unwrap();
        assert_eq!(
            tool["annotations"]["readOnlyHint"] == true,
            read_only,
            "{name}"
        );
        let schema = &tool["inputSchema"];
        if name == "rule_watch_status" {
            // rmcp publishes the standard empty schema for a no-argument tool.
            assert_eq!(schema, &json!({"type":"object","properties":{}}));
        } else {
            assert_eq!(schema["additionalProperties"], false, "{name}");
        }
        if matches!(name, "rolled_sheet" | "cage_redefine") {
            let required = schema["required"].as_array().unwrap();
            assert!(
                required.contains(&json!("document_id"))
                    && required.contains(&json!("geometry_version"))
            );
            assert!(!required.contains(&json!("commit")));
        }
    }
    let idle = c.ok("rule_watch_status", json!({}));
    assert_eq!(idle["running"], false);
    let shape = json!({"seed":{"kind":"box","size_mm":[10,10,10]}});
    let scan = c.ok(
        "mesh_heal",
        json!({"input":{"kind":"shape","shape":shape},"repair":true}),
    );
    assert_eq!(scan["intersections"], 0);
    assert_eq!(scan["repair"]["single_closed_shell"], true);
    assert!((scan["repair"]["metrics"]["volume_mm3"].as_f64().unwrap() - 1000.).abs() < 1e-6);
    let valid = json!({"shape":{"seed":{"kind":"box","size_mm":[10,10,10]}},"vertices":[5,6,7,8],"delta_mm":[0,0,-12]});
    let reduced = c.ok("cage_repair", valid.clone());
    assert_eq!(reduced["fraction"], 0.5);
    assert_eq!(reduced["repaired"], true);
    let mesh = c.ok("cage_plan", json!({"shape":reduced["shape"]}));
    assert!((mesh["volume_mm3"].as_f64().unwrap() - 400.).abs() < 1e-5);
    for vertices in [json!([]), json!([0]), json!([9]), json!([1, 1])] {
        let mut invalid = valid.clone();
        invalid["vertices"] = vertices;
        assert_eq!(c.call("cage_repair", invalid)["result"]["isError"], true);
    }
}
