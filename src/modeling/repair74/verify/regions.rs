//! One reviewed region corresponds to one trimmed face. Each physical loop
//! must match exactly one reviewed boundary with the same topological role.
use super::*;

pub(super) struct Patch<'a> {
    // The outer rim is first, followed by its inner loops in any order.
    pub(super) rims: Vec<&'a Value>,
    pub(super) area: f64,
    pub(super) edges: usize,
}

impl<'a> Patch<'a> {
    fn new(rims: Vec<&'a Value>) -> Result<Self> {
        let mut edges = 0;
        let mut area = 0.;
        for (i, rim) in rims.iter().enumerate() {
            let count = rim["edge_count"]
                .as_u64()
                .context("Missing rim edge count")?;
            let size = rim["area_mm2"].as_f64().context("Missing opening area")?;
            ensure!(
                (1..=256).contains(&count) && size > 0.,
                "Invalid opening dimensions"
            );
            area += if i == 0 { size } else { -size };
            edges += count as usize;
        }
        ensure!(area.is_finite() && area > 0., "Invalid net patch area");
        Ok(Self { rims, area, edges })
    }

    pub(super) fn single(rim: &'a Value) -> Result<Self> {
        Self::new(vec![rim])
    }

    // A first stitch may already close the entire solid. Accept that case
    // only when all three lists explicitly confirm that no patch is needed.
    pub(super) fn stitched(selection: &'a Value) -> Result<Vec<Self>> {
        let openings = selection["openings"]
            .as_array()
            .context("Missing openings")?;
        let regions = selection["regions"]
            .as_array()
            .context("Missing patch regions")?;
        let groups = selection["patch_loops"]
            .as_array()
            .context("Missing patch loops")?;
        ensure!(
            selection["opening_count"] == openings.len()
                && selection["region_count"] == regions.len()
                && groups.len() == regions.len(),
            "Inconsistent stitched opening or region count"
        );
        if openings.is_empty() {
            ensure!(groups.is_empty(), "Unexpected patch on closed stitch");
            return Ok(Vec::new());
        }
        let patches = Self::regions(selection)?;
        for (group, patch) in groups.iter().zip(&patches) {
            let ids = group.as_array().context("Missing region loop IDs")?;
            ensure!(
                ids.iter().eq(patch.rims.iter().map(|rim| &rim["id"])),
                "Stitched patch loops differ from the reviewed region"
            );
        }
        Ok(patches)
    }

    pub(super) fn regions(selection: &'a Value) -> Result<Vec<Self>> {
        let openings = selection["openings"]
            .as_array()
            .context("Missing openings")?;
        ensure!((1..=32).contains(&openings.len()), "Invalid opening count");
        let mut by_id = BTreeMap::new();
        for rim in openings {
            let id = rim["id"].as_u64().context("Missing rim ID")?;
            ensure!(
                (1..=openings.len() as u64).contains(&id) && by_id.insert(id, rim).is_none(),
                "Invalid or duplicate opening ID"
            );
        }
        let mut result = Vec::new();
        for region in selection["regions"]
            .as_array()
            .context("Missing patch regions")?
        {
            let holes = region["hole_ids"].as_array().context("Missing hole IDs")?;
            let rims = std::iter::once(&region["outer_id"])
                .chain(holes)
                .map(|id| {
                    by_id
                        .remove(&id.as_u64().context("Invalid region rim ID")?)
                        .context("Unknown or repeated rim in patch regions")
                })
                .collect::<Result<_>>()?;
            let patch = Self::new(rims)?;
            let area = region["area_mm2"]
                .as_f64()
                .context("Missing net patch area")?;
            ensure!(
                close(area, patch.area),
                "Patch area does not account for its holes"
            );
            result.push(patch);
        }
        ensure!(by_id.is_empty(), "Patch regions omit an opening");
        Ok(result)
    }

    pub(super) fn matches(&self, actual: &[(bool, Boundary)]) -> Result<bool> {
        if actual.len() != self.rims.len() {
            return Ok(false);
        }
        let mut used = vec![false; self.rims.len()];
        for (outer, boundary) in actual {
            let mut found = false;
            for (i, rim) in self.rims.iter().enumerate() {
                if *outer == (i == 0) && boundary.matches(rim)? {
                    if found || used[i] {
                        return Ok(false);
                    }
                    found = true;
                    used[i] = true;
                }
            }
            if !found {
                return Ok(false);
            }
        }
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    const CORNERS: [P3; 4] = [[0., 0., 3.], [10., 0., 3.], [10., 12., 3.], [0., 12., 3.]];

    fn selection() -> Value {
        let circle = |id: usize, x: f64| {
            json!({
                "id":id, "kind":"circle", "edge_count":1, "area_mm2":PI,
                "center_mm":[x,6.,3.], "normal":[0.,0.,1.], "radius_mm":1.
            })
        };
        // Neither the source IDs nor the native order put the outer loop first.
        let outer = json!({"id":2, "kind":"polygon", "edge_count":4,
            "points_mm":CORNERS, "area_mm2":120.});
        json!({
            "openings":[circle(4,7.), circle(3,20.), outer, circle(1,3.)],
            "regions":[
                {"id":1,"outer_id":2,"hole_ids":[1,4],"area_mm2":120.-2.*PI},
                {"id":2,"outer_id":3,"hole_ids":[],"area_mm2":PI}
            ]
        })
    }

    fn circle(x: f64) -> Boundary {
        Boundary::Circle {
            center: [x, 6., 3.],
            axis: [0., 0., -1.],
            radius: 1.,
        }
    }

    fn plate() -> [(bool, Boundary); 3] {
        let [a, b, c, d] = CORNERS;
        [
            (false, circle(7.)),
            (
                true,
                Boundary::Polygon(vec![[d, c], [b, a], [a, d], [c, b]]),
            ),
            (false, circle(3.)),
        ]
    }

    #[test]
    fn net_area_and_boundaries_follow_ids_across_reordering() -> Result<()> {
        let before = selection();
        let patches = Patch::regions(&before)?;
        assert_eq!(patches.len(), 2);
        assert_eq!(patches[0].edges, 6);
        assert!(close(patches[0].area, 120. - 2. * PI));
        assert!(patches[0].matches(&plate())?);
        assert!(patches[1].matches(&[(true, circle(20.))])?);
        assert!(!patches[1].matches(&[(true, circle(3.))])?);
        Ok(())
    }

    #[test]
    fn only_a_stitch_can_have_explicitly_empty_regions() -> Result<()> {
        let input =
            json!({"opening_count":0,"openings":[],"region_count":0,"regions":[],"patch_loops":[]});
        assert!(Patch::stitched(&input)?.is_empty());
        assert!(Patch::regions(&input).is_err());
        for field in [
            "opening_count",
            "openings",
            "region_count",
            "regions",
            "patch_loops",
        ] {
            let mut missing = input.clone();
            missing.as_object_mut().unwrap().remove(field);
            assert!(Patch::stitched(&missing).is_err(), "{field}");
        }
        let mut extra = input;
        extra["regions"] = json!([{"outer_id":1,"hole_ids":[]}]);
        extra["region_count"] = json!(1);
        extra["patch_loops"] = json!([[1]]);
        assert!(Patch::stitched(&extra).is_err());
        Ok(())
    }

    #[test]
    fn stitched_regions_bind_counts_outer_and_hole_ids() -> Result<()> {
        let mut input = selection();
        input["opening_count"] = json!(4);
        input["region_count"] = json!(2);
        input["patch_loops"] = json!([[2, 1, 4], [3]]);
        let patches = Patch::stitched(&input)?;
        assert_eq!(patches.len(), 2);
        assert!(patches[0].matches(&plate())?);
        assert!(patches[1].matches(&[(true, circle(20.))])?);
        for (field, invalid) in [
            ("opening_count", json!(3)),
            ("region_count", json!(1)),
            ("patch_loops", json!([[2, 1, 4]])),
            ("patch_loops", json!([[1, 2, 4], [3]])),
            ("patch_loops", json!([[2, 1], [3, 4]])),
            ("patch_loops", json!([[2, 1, 4], null])),
        ] {
            let mut changed = input.clone();
            changed[field] = invalid;
            assert!(Patch::stitched(&changed).is_err(), "{field}");
        }
        Ok(())
    }

    #[test]
    fn reject_missing_reused_and_unknown_rims_or_wrong_net_area() {
        for (path, invalid) in [
            ("/regions/0/hole_ids", json!([4, 4])),
            ("/regions/0/hole_ids", json!([1, 5])),
            ("/regions/0/outer_id", json!(0)),
            ("/regions/1/outer_id", json!(4)),
            ("/regions/0/area_mm2", json!(120.)),
            ("/openings/0/id", json!(3)),
            ("/openings/0/area_mm2", json!(124.)),
        ] {
            let mut input = selection();
            *input.pointer_mut(path).unwrap() = invalid;
            assert!(Patch::regions(&input).is_err(), "{path}");
        }
        let mut input = selection();
        input["regions"].as_array_mut().unwrap().pop();
        assert!(Patch::regions(&input).is_err());
    }

    #[test]
    fn reject_wrong_outer_role_or_repeated_or_ambiguous_hole() -> Result<()> {
        let before = selection();
        let patches = Patch::regions(&before)?;
        let mut actual = plate();
        assert!(!patches[0].matches(&actual[1..])?);
        actual[0].0 = true;
        actual[1].0 = false;
        assert!(!patches[0].matches(&actual)?);
        actual = plate();
        actual[0].1 = circle(3.);
        assert!(!patches[0].matches(&actual)?);
        let mut ambiguous = selection();
        ambiguous["openings"][0]["center_mm"] = json!([3., 6., 3.]);
        assert!(!Patch::regions(&ambiguous)?[0].matches(&actual)?);
        Ok(())
    }

    #[test]
    fn reject_displaced_tilted_or_resized_circular_hole() -> Result<()> {
        let before = selection();
        let patches = Patch::regions(&before)?;
        let at = [7., 6., 3.];
        let axis = [0., 0., 1.];
        for (center, axis, radius) in [
            ([7., 6., 3. + 2. * EPS], axis, 1.),
            (at, unit([2. * EPS, 0., 1.])?, 1.),
            (at, axis, 1. + 2. * EPS),
        ] {
            let mut actual = plate();
            actual[0].1 = Boundary::Circle {
                center,
                axis,
                radius,
            };
            assert!(!patches[0].matches(&actual)?);
        }
        Ok(())
    }
}
