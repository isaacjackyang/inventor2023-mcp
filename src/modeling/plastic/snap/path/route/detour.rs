//! Keeper insertion, lift and bending on a bounded grid.
//! Each edge moves only one axis. Use swept bars for translation and the
//! continuous arm motion bound for bending, independently of direction.
use super::*;
use std::collections::BinaryHeap;

impl Grid {
    pub(super) fn detour(
        &self,
        pair: &Pair,
        endpoints: &[SnapPosition],
        target: f64,
        report: &mut Value,
    ) -> Option<Vec<SnapPosition>> {
        let n = self.bends.len();
        let width = self.offsets.len();
        let layers = self.lifts.len();
        let plane = n * width;
        let count = plane * layers;
        let index = |p: SnapPosition, bend: usize| {
            let col = self.offsets.iter().position(|&x| x == p.offset_mm)?;
            let layer = self.lifts.iter().position(|&y| y == p.lift())?;
            Some(col * n + bend + layer * plane)
        };
        let start = index(endpoints[0], self.start)?;
        let goal = index(endpoints[1], self.finish)?;
        let at = |k: usize| SnapPosition {
            offset_mm: self.offsets[k / n % width],
            deflection_mm: self.bends[k % n],
            lift_mm: (layers > 1).then(|| self.lifts[k / plane]),
        };
        let mut scores = vec![0.; count];
        let mut prev = vec![usize::MAX; count];
        let mut gaps = vec![None; count];
        let mut gap = |k: usize| {
            *gaps[k].get_or_insert_with(|| {
                let p = at(k);
                self.rows[k % n].clearance(&pair.swept_bars(p, p), self.cap)
            })
        };
        // Best bottleneck first. Positive finite scores preserve ordering
        // as unsigned IEEE bits. Improved labels supersede stale entries.
        let mut queue = BinaryHeap::new();
        scores[start] = pair.gap;
        queue.push((pair.gap.to_bits(), start));
        report["offset_levels"] = json!(width);
        report["deflection_levels"] = json!(n);
        if layers > 1 {
            report["lift_levels"] = json!(layers);
        }
        let mut visited = 0;
        while let Some((bits, k)) = queue.pop() {
            let score = f64::from_bits(bits);
            if scores[k] != score {
                continue;
            }
            visited += 1;
            if k == goal {
                break;
            }
            let (col, row, layer) = (k / n % width, k % n, k / plane);
            let mut visit = |v: usize| {
                if scores[v] >= score {
                    return;
                }
                let edge = if v / n == k / n {
                    gap(k).min(gap(v)) - self.motion[row.min(v % n)]
                } else {
                    let bars = pair.swept_bars(at(k), at(v));
                    self.rows[row].clearance(&bars, pair.gap)
                };
                let candidate = score.min(edge);
                if candidate > target && candidate > scores[v] {
                    scores[v] = candidate;
                    prev[v] = k;
                    queue.push((candidate.to_bits(), v));
                }
            };
            if row > 0 {
                visit(k - 1);
            }
            if row + 1 < n {
                visit(k + 1);
            }
            if col > 0 && self.reverse_x {
                visit(k - n);
            }
            if col + 1 < width {
                visit(k + n);
            }
            if layer > 0 {
                visit(k - plane);
            }
            if layer + 1 < layers {
                visit(k + plane);
            }
        }
        report["visited_nodes"] = json!(visited);
        if scores[goal] <= target {
            return None;
        }
        report["grid_lower_bound_mm"] = json!(scores[goal]);
        let mut path = vec![endpoints[1]];
        let mut k = goal;
        let mut last = None;
        while k != start {
            let v = prev[k];
            let direction = (k.abs_diff(v), k > v);
            if last.is_some_and(|d| d != direction) {
                path.push(at(k));
            }
            last = Some(direction);
            k = v;
        }
        path.push(endpoints[0]);
        path.reverse();
        Some(path)
    }
}
