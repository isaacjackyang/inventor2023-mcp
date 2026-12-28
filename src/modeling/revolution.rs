//! Two angular extents in one native revolution, or the two sectors built by sector.rs.
use super::*;

#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum AngleSource {
    /// Offline comparison, in degrees from the shared sketch on each side.
    Nominal { current_deg: [f64; 2] },
    /// Omit opposite_feature for an existing two-direction feature or a driven sector_revolve.
    Active {
        document_id: String,
        feature: String,
        opposite_feature: Option<String>,
    },
}
request!(RevolutionPlan {
    source: AngleSource,
    /// Target [primary, opposite]. Both positive, sum at most 360.
    angles_deg: [f64; 2]
});

const EPS: f64 = 1e-7;

fn steps(old: [f64; 2], new: [f64; 2]) -> Result<Vec<usize>> {
    for (v, tol) in [(old, EPS), (new, 0.)] {
        ensure!(
            v.iter().all(|x| x.is_finite() && *x > 1e-6) && v[0] + v[1] <= 360. + tol,
            "Both angles must exceed 0.000001 degrees and total at most 360 degrees"
        );
    }
    let mut order: Vec<_> = (0..2).filter(|&i| (new[i] - old[i]).abs() > EPS).collect();
    order.sort_by_key(|&i| new[i] > old[i]);
    Ok(order)
}

fn coverage(old: [f64; 2], new: [f64; 2]) -> Result<Value> {
    let order = steps(old, new)?;
    let before = (old[0] + old[1]).min(360.);
    let after = new[0] + new[1];
    // The two sectors can meet again across the 360 degree seam.
    let union = (old[0].max(new[0]) + old[1].max(new[1])).min(360.);
    let names = ["primary", "opposite"];
    let write_order: Vec<_> = order.iter().map(|&i| names[i]).collect();
    Ok(
        json!({"current_deg":old,"angles_deg":new,"before_deg":before,"after_deg":after,
        "retained_deg":(before+after-union).max(0.),"removed_deg":union-after,"added_deg":union-before,
        "write_order":write_order}),
    )
}

pub(super) fn literal(expression: &str) -> bool {
    angle_literal(expression).is_some_and(|v| v > 0.)
}
pub(super) fn angle_literal(expression: &str) -> Option<f64> {
    let s = expression.trim().to_ascii_lowercase();
    let val = ["deg", "rad", "°", "度"]
        .iter()
        .find_map(|unit| s.strip_suffix(unit))
        .unwrap_or(&s)
        .trim();
    val.replace(',', ".")
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
}
/// Inventor 2023 reports the creation side on both extents of an asymmetric
/// two-direction revolution (Revolution1 made by PartRevolveCmd: 20993 and
/// 20993). ExtentTwo always sweeps the other way, so derive its direction.
pub(super) fn native_second(first: i32, reported: i32) -> Result<i32> {
    let opposite = match first {
        20993 => 20994,
        20994 => 20993,
        _ => bail!("Expected a positive or negative first angle extent"),
    };
    ensure!(
        reported == first || reported == opposite,
        "Unexpected direction on the second angle extent"
    );
    Ok(opposite)
}
struct Side {
    parameter: Obj,
    degrees: f64,
    name: String,
    expression: String,
    direction: i32,
    independent: bool,
}
impl Side {
    fn read(f: &Obj, second: bool) -> Result<Self> {
        let (kind, prop) = if second {
            ("ExtentTwoType", "ExtentTwo")
        } else {
            ("ExtentType", "Extent")
        };
        ensure!(
            f.int(kind)? == 20738,
            "Expected an angle extent on each side"
        );
        let extent = f.obj(prop)?;
        let parameter = extent.obj("Angle")?;
        Self::from_parameter(parameter, extent.int("Direction")?)
    }
    fn from_parameter(parameter: Obj, direction: i32) -> Result<Self> {
        let expression = parameter.text("Expression")?;
        Ok(Self {
            name: parameter.text("Name")?,
            degrees: parameter.number("Value")?.to_degrees(),
            direction,
            independent: literal(&expression) && parameter.obj("DrivenBy")?.int("Count")? == 0,
            parameter,
            expression,
        })
    }
    fn describe(&self) -> Value {
        json!({"parameter":self.name,"expression":self.expression,"angle_deg":self.degrees,
            "direction":if self.direction==20993{"positive"}else{"negative"},"independent_literal":self.independent})
    }
}
struct Pair {
    sides: [Side; 2],
    view: Value,
}
impl Pair {
    fn read(c: &Obj, name: &str, other: Option<&str>) -> Result<Self> {
        let list = c.obj("Features")?.obj("RevolveFeatures")?;
        let load = |n: &str| -> Result<Obj> {
            check::label(n)?;
            let item = list.item(n)?;
            ensure!(
                item.text("Name")? == n && item.int("HealthStatus")? == 11778,
                "Expected a healthy, up-to-date revolution with exact name {n}"
            );
            Ok(item)
        };
        let f = load(name)?;
        let two = f.flag("IsTwoDirectional")?;
        if !two && other.is_none() {
            let drivers = driven_sector::read_drivers(c, &f, name).context(
                "Supply opposite_feature for paired revolutions or select a driven sector",
            )?;
            let [a, b] = drivers.parameters;
            let first = Side::from_parameter(a, drivers.direction)?;
            let second = Side::from_parameter(
                b,
                if drivers.direction == 20993 {
                    20994
                } else {
                    20993
                },
            )?;
            let view = json!({"feature":name,"opposite_feature":null,"native_two_directional":false,
                "construction":"rotated_start_plane","drivers":drivers.report,
                "primary":first.describe(),"opposite":second.describe(),"operation":f.int("Operation")?,
                "geometry_version":c.text("ModelGeometryVersion")?});
            return Ok(Self {
                sides: [first, second],
                view,
            });
        }
        ensure!(
            two == other.is_none(),
            "Supply opposite_feature only for two separate one-sided revolutions"
        );
        let first = Side::read(&f, false)?;
        let second = if let Some(n) = other {
            let g = load(n)?;
            ensure!(
                !f.same(&g)? && !g.flag("IsTwoDirectional")?,
                "Expected a different one-sided opposite revolution"
            );
            ensure!(
                matches!(f.int("Operation")?, 20484 | 20485)
                    && f.int("Operation")? == g.int("Operation")?,
                "Pair two new-body revolutions or two surfaces"
            );
            ensure!(
                f.obj("AxisEntity")?.same(&g.obj("AxisEntity")?)?
                    && f.obj("Profile")?
                        .obj("Parent")?
                        .same(&g.obj("Profile")?.obj("Parent")?)?,
                "Pair must use the same sketch and axis"
            );
            Side::read(&g, false)?
        } else {
            let mut s = Side::read(&f, true)?;
            s.direction = native_second(first.direction, s.direction)?;
            s
        };
        ensure!(
            first.name != second.name
                && matches!(
                    (first.direction, second.direction),
                    (20993, 20994) | (20994, 20993)
                ),
            "Expected distinct angle parameters in opposite directions"
        );
        let view = json!({"feature":name,"opposite_feature":other,"native_two_directional":two,
            "primary":first.describe(),"opposite":second.describe(),"operation":f.int("Operation")?,
            "geometry_version":c.text("ModelGeometryVersion")?});
        Ok(Self {
            sides: [first, second],
            view,
        })
    }
    fn angles(&self) -> [f64; 2] {
        self.sides.each_ref().map(|s| s.degrees)
    }
    fn review(&self, doc: &str, new: [f64; 2]) -> Result<Value> {
        if self.view["construction"] == "rotated_start_plane" {
            driven_sector::check_angles(new)?;
        }
        let mut r = coverage(self.angles(), new)?;
        let order = steps(self.angles(), new)?;
        r["source"] = self.view.clone();
        let ready = !order.is_empty() && order.iter().all(|&i| self.sides[i].independent);
        r["editable"] = json!(ready);
        if ready {
            r["fingerprint"] = json!(references::hash(json!([doc, r]).to_string().as_bytes()));
        } else {
            r["reason"] = json!(if order.is_empty() {
                "No change"
            } else {
                "Only independent numeric angle literals can be replaced"
            });
        }
        Ok(r)
    }
}

pub fn revolution_plan(p: RevolutionPlan) -> Result<Value> {
    match p.source {
        AngleSource::Nominal { current_deg } => {
            let mut r = coverage(current_deg, p.angles_deg)?;
            r["editable"] = json!(false);
            Ok(r)
        }
        AngleSource::Active {
            document_id,
            feature,
            opposite_feature,
        } => {
            let d = target(&connect()?, &document_id, &[PART])?;
            Pair::read(
                &d.obj("ComponentDefinition")?,
                &feature,
                opposite_feature.as_deref(),
            )?
            .review(&document_id, p.angles_deg)
        }
    }
}

pub(super) fn apply(
    x: &Ctx<'_>,
    doc: &str,
    name: &str,
    other: Option<&str>,
    new: [f64; 2],
    fingerprint: &str,
) -> Result<Value> {
    let pair = Pair::read(x.c, name, other)?;
    let plan = pair.review(doc, new)?;
    ensure!(
        plan["fingerprint"].as_str() == Some(fingerprint),
        "Missing or stale angle preview. Review the independent angle parameters again."
    );
    let order = steps(pair.angles(), new)?;
    for &i in &order {
        pair.sides[i].parameter.set("Value", new[i].to_radians())?;
    }
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?,
        "Failed to rebuild revolutions"
    );
    let after = Pair::read(x.c, name, other)?;
    ensure!(
        after.view["operation"] == pair.view["operation"],
        "Operation changed"
    );
    if pair.view["construction"] == "rotated_start_plane" {
        for k in [
            "sketch",
            "axis",
            "origin_point",
            "reference_plane",
            "start_plane",
            "start_expression",
            "sweep_expression",
            "start_parameter",
            "sweep_parameter",
        ] {
            ensure!(
                pair.view["drivers"][k] == after.view["drivers"][k],
                "Driven sector changed binding: {k}"
            );
        }
    }
    for (i, s) in after.sides.iter().enumerate() {
        let before = &pair.sides[i];
        ensure!(
            s.name == before.name
                && s.direction == before.direction
                && (s.degrees - new[i]).abs() <= EPS,
            "Angle parameter, direction or value changed unexpectedly"
        );
        if !order.contains(&i) {
            ensure!(
                s.expression == before.expression,
                "Untouched expression changed"
            );
        }
    }
    Ok(json!({"features":x.features()?.int("Count")?,"before":pair.view,"after":after.view}))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wrapped_sectors() {
        let p = coverage([320., 10.], [10., 320.]).unwrap();
        assert_eq!(p["retained_deg"], 300.);
        assert_eq!(p["added_deg"], 30.);
        assert_eq!(p["removed_deg"], 30.);
        assert_eq!(steps([5., 355.], [355., 5.]).unwrap(), vec![1, 0]);
        assert_eq!(steps([5., 35.], [5., 4.]).unwrap(), vec![1]);
        assert!(steps([3., 4.], [3., f64::NAN]).is_err());
    }
    #[test]
    fn native_two_direction_sides() {
        // Both extents of the dev.60 UI fixture read 20993.
        assert_eq!(native_second(20993, 20993).unwrap(), 20994);
        assert_eq!(native_second(20994, 20994).unwrap(), 20993);
        assert_eq!(native_second(20993, 20994).unwrap(), 20994);
        assert!(native_second(20995, 20995).is_err());
        assert!(native_second(20993, 20995).is_err());
    }
    #[test]
    fn independent_literals() {
        for s in ["50 deg", "1,25 rad", "0.75°", "1.34e-5 deg", " 30 度 "] {
            assert!(literal(s));
        }
        for s in [
            "d1",
            "Width / 1 mm * 5 deg",
            "4 deg + 2 deg",
            "3*2 deg",
            "NaN",
            "inf",
            "1.2.3",
            "",
        ] {
            assert!(!literal(s));
        }
    }
}
