use super::*;

fn pose() -> Pose {
    Pose {
        eye_mm: [0., 0., 100.],
        target_mm: [0.; 3],
        up: [0., 1., 0.],
        extents_mm: [50., 25.],
    }
}

fn fixture() -> Trace {
    let p = pose();
    let pan = Pose {
        eye_mm: [10., 5., 100.],
        target_mm: [10., 5., 0.],
        ..p
    };
    let zoom = Pose {
        extents_mm: [30., 15.],
        ..pan
    };
    let orbit = Pose {
        eye_mm: [110., 5., 0.],
        ..zoom
    };
    Trace {
        format: FORMAT.into(),
        document_id: "plate".into(),
        geometry_version: "epoch".into(),
        viewport_px: [1600, 900],
        frames: [
            (p, Gesture::Start),
            (pan, Gesture::Pan),
            (zoom, Gesture::Zoom),
            (orbit, Gesture::Orbit),
        ]
        .into_iter()
        .enumerate()
        .map(|(i, (camera, gesture))| Frame {
            at_ms: i as u64 * 125,
            camera,
            gesture,
        })
        .collect(),
        frame_count: 4,
        complete: true,
    }
}

#[test]
fn navigation_classification_and_guards() -> Result<()> {
    let input = fixture();
    let trace: Trace = serde_json::from_slice(&serde_json::to_vec(&input)?)?;
    trace.check("plate", "epoch")?;
    assert_eq!(
        trace.summary()["gestures"],
        json!({"pan":1,"zoom":1,"orbit":1})
    );
    assert!(trace.check("other", "epoch").is_err());
    assert!(trace.check("plate", "stale").is_err());
    // A different fitted rectangle is valid in the original window.
    let mut refitted = fixture();
    refitted.frames[2].camera.extents_mm = [20., 20.];
    refitted.check("plate", "epoch")?;
    assert!(pose().change(&pose()).is_none());
    assert_eq!(pose().change(&trace.frames[2].camera), Some(Gesture::Zoom));
    Ok(())
}
#[test]
fn reject_damaged_or_ambiguous_recordings() -> Result<()> {
    let sample = serde_json::to_value(fixture())?;
    for (path, value) in [
        ("/format", json!("unknown")),
        ("/complete", json!(false)),
        ("/frame_count", json!(3)),
        ("/frames/0/at_ms", json!(4)),
        ("/frames/2/at_ms", json!(125)),
        ("/frames/0/gesture", json!("pan")),
        ("/frames/2/gesture", json!("orbit")),
        ("/frames/0/camera/eye_mm", json!([0, 0, 0])),
        ("/frames/0/camera/target_mm", json!([0, 0, 1e12])),
        ("/frames/0/camera/up", json!([0, 0, 1])),
        ("/frames/0/camera/up", json!([0, 0, 0])),
        ("/frames/3/camera/extents_mm", json!([0, 1])),
        ("/viewport_px", json!([0, 2])),
    ] {
        let mut row = sample.clone();
        *row.pointer_mut(path).unwrap() = value;
        assert!(
            serde_json::from_value::<Trace>(row)?
                .check("plate", "epoch")
                .is_err(),
            "{path}"
        );
    }
    let mut extra = sample;
    extra["frames"][1]["keys"] = json!([]);
    assert!(serde_json::from_value::<Trace>(extra).is_err());
    Ok(())
}

#[test]
fn stop_is_scoped_to_existing_recording() -> Result<()> {
    let worker = GestureRecorder::default();
    assert_eq!(worker.status()?, json!({"running":false,"phase":"idle"}));
    assert!(
        worker
            .stop(GestureStop {
                recording_id: "old".into()
            })
            .is_err()
    );
    worker.request_stop();
    worker.shutdown();
    Ok(())
}
