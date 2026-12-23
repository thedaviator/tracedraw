//! Smooth mesh nodes: the two handles of a grid line on either side of the
//! node lie on one straight line through it, so the line has no corner.

use crate::geometry::Vec2;
use crate::style::{Mesh, MeshHandle};

const ALL: [MeshHandle; 4] = [
    MeshHandle::Right,
    MeshHandle::Left,
    MeshHandle::Down,
    MeshHandle::Up,
];

/// `v` as a direction; `None` for a handle on its node.
fn unit(v: Vec2) -> Option<Vec2> {
    let d = v / v.hypot();
    (d.x.is_finite() && d.y.is_finite()).then_some(d)
}

impl Mesh {
    /// The handle on the other side of node `i` from its handle `h`, on
    /// the same grid line, with the node it belongs to: the node itself,
    /// or its copy where the rings of a spoke and ring mesh close. Across
    /// the centre it is the spoke opposite, when their number is even.
    /// `None` where the line ends.
    fn opposite(&self, i: usize, h: MeshHandle) -> Option<(usize, MeshHandle)> {
        self.neighbour(i, h)?;
        let (r, c) = self.row_col(i);
        let cols = self.cols as usize;
        let row = r * (cols + 1);
        let rings = self.is_rings();
        let (j, back) = match h {
            MeshHandle::Down if rings && r == 0 => {
                let half = cols.is_multiple_of(2).then_some(cols / 2)?;
                ((c + half) % cols, MeshHandle::Down)
            }
            MeshHandle::Right if rings && c == 0 => (row + cols, MeshHandle::Left),
            MeshHandle::Left if rings && c == cols => (row, MeshHandle::Right),
            MeshHandle::Right => (i, MeshHandle::Left),
            MeshHandle::Left => (i, MeshHandle::Right),
            MeshHandle::Down => (i, MeshHandle::Up),
            MeshHandle::Up => (i, MeshHandle::Down),
        };
        self.neighbour(j, back)?;
        Some((j, back))
    }

    /// Handle `h` of node `i` from the node.
    fn reach(&self, i: usize, h: MeshHandle) -> Option<Vec2> {
        Some(self.handle_point(i, h)? - self.nodes.get(i)?.pos)
    }

    /// The handle opposite handle `h` of node `i` turned in line with it,
    /// as long as it was.
    pub(crate) fn turn_opposite(&mut self, i: usize, h: MeshHandle) {
        let turned = || {
            let (j, back) = self.opposite(i, h)?;
            let along = unit(self.reach(i, h)?)?;
            let to = self.nodes.get(j)?.pos - along * self.reach(j, back)?.hypot();
            Some((j, back, to))
        };
        if let Some((j, back, to)) = turned() {
            self.place_handle(j, back, to);
        }
    }

    /// Make node `i`, with its copies, smooth or a cusp. Smooth turns the
    /// two handles of each grid line through the node to the direction
    /// between them, each as long as it was; a cusp leaves them where they
    /// are, free to move apart.
    pub fn set_node_smooth(&mut self, i: usize, on: bool) {
        let nodes = self.linked(i);
        for &k in &nodes {
            if let Some(n) = self.nodes.get_mut(k) {
                n.smooth = on;
            }
        }
        if !on {
            return;
        }
        let mut done: Vec<(usize, MeshHandle)> = Vec::new();
        for &k in &nodes {
            for h in ALL {
                let Some((j, back)) = self.opposite(k, h) else {
                    continue;
                };
                if done.contains(&(k, h)) {
                    continue;
                }
                done.extend([(k, h), (j, back)]);
                let (Some(a), Some(b)) = (self.reach(k, h), self.reach(j, back)) else {
                    continue;
                };
                let (Some(ua), Some(ub)) = (unit(a), unit(b)) else {
                    continue;
                };
                // Folded back on itself, the line takes the one handle's
                // direction.
                let along = unit(ua - ub)
                    .filter(|_| (ua - ub).hypot() > 1e-6)
                    .unwrap_or(ua);
                let Some(pos) = self.nodes.get(k).map(|n| n.pos) else {
                    continue;
                };
                self.place_handle(k, h, pos + along * a.hypot());
                self.place_handle(j, back, pos - along * b.hypot());
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::color::Color;
    use crate::geometry::{Rect, Shape as _};

    /// How far the two handles are from lying in line through the node.
    fn bend(m: &Mesh, i: usize, h: MeshHandle) -> f64 {
        let (j, back) = m.opposite(i, h).expect("a line through the node");
        let a = unit(m.reach(i, h).expect("handle")).expect("length");
        let b = unit(m.reach(j, back).expect("handle")).expect("length");
        (a + b).hypot()
    }

    fn rings(spokes: u32) -> Mesh {
        let area = Rect::new(0.0, 0.0, 80.0, 80.0).to_path(0.1);
        Mesh::rings_over(&area, 2, spokes, Color::BLACK).expect("mesh")
    }

    #[test]
    fn a_grid_node_is_smoothed_and_its_handles_turn_together() {
        let mut m = Mesh::new(Rect::new(0.0, 0.0, 60.0, 60.0), 2, 2, Color::BLACK);
        assert!(m.move_handle(4, MeshHandle::Right, Vec2::new(0.0, 9.0)));
        // A cusp: the handle opposite stayed.
        assert!(bend(&m, 4, MeshHandle::Right) > 0.1);
        let lengths = |m: &Mesh| ALL.map(|h| m.reach(4, h).expect("handle").hypot());
        let was = lengths(&m);
        m.set_node_smooth(4, true);
        for (a, b) in lengths(&m).iter().zip(was) {
            assert!((a - b).abs() < 1e-9);
        }
        assert!(bend(&m, 4, MeshHandle::Right) < 1e-9);
        assert!(bend(&m, 4, MeshHandle::Up) < 1e-9);
        // Dragged, one turns the other and leaves its length.
        let left = m.reach(4, MeshHandle::Left).expect("handle").hypot();
        assert!(m.move_handle(4, MeshHandle::Right, Vec2::new(-3.0, -14.0)));
        assert!(bend(&m, 4, MeshHandle::Left) < 1e-9);
        let now = m.reach(4, MeshHandle::Left).expect("handle").hypot();
        assert!((now - left).abs() < 1e-9);
        // A cusp again keeps the shape, then moves one handle alone.
        let smooth = m.clone();
        m.set_node_smooth(4, false);
        for (a, b) in m.nodes.iter().zip(&smooth.nodes) {
            assert_eq!((a.pos, a.handles), (b.pos, b.handles));
        }
        m.move_handle(4, MeshHandle::Right, Vec2::new(0.0, 8.0));
        assert_eq!(
            m.handle_point(4, MeshHandle::Left),
            smooth.handle_point(4, MeshHandle::Left)
        );
        // On the edge and in a corner only the lines that go through.
        for i in [0, 1, 3, 8] {
            m.set_node_smooth(i, true);
        }
        assert!(m.opposite(0, MeshHandle::Right).is_none());
        assert!(bend(&m, 1, MeshHandle::Right) < 1e-9);
    }

    #[test]
    fn the_node_the_rings_close_at_and_the_centre_are_smooth_too() {
        let mut m = rings(8);
        let (first, last) = (2 * 9, 2 * 9 + 8);
        m.move_handle(first, MeshHandle::Right, Vec2::new(-2.0, 15.0));
        assert!(bend(&m, first, MeshHandle::Right) > 0.1);
        m.set_node_smooth(first, true);
        assert!(m.nodes[first].smooth && m.nodes[last].smooth);
        assert!(bend(&m, first, MeshHandle::Right) < 1e-9);
        // Either copy's handle turns the other's.
        m.move_handle(last, MeshHandle::Left, Vec2::new(4.0, -12.0));
        assert!(bend(&m, first, MeshHandle::Right) < 1e-9);
        assert!(m.is_rings());
        // The centre: each spoke with the one opposite.
        m.move_handle(3, MeshHandle::Down, Vec2::new(5.0, 6.0));
        m.set_node_smooth(0, true);
        for c in 0..8 {
            assert!(bend(&m, c, MeshHandle::Down) < 1e-9, "{c}");
        }
        m.move_handle(8, MeshHandle::Down, Vec2::new(5.0, 1.0));
        assert!(bend(&m, 4, MeshHandle::Down) < 1e-9);
        assert!(m.is_rings());
        // An odd number of spokes has none opposite: they stay.
        let mut odd = rings(5);
        let was = odd.clone();
        odd.set_node_smooth(0, true);
        for (a, b) in odd.nodes.iter().zip(&was.nodes) {
            assert_eq!((a.pos, a.handles), (b.pos, b.handles));
        }
    }

    #[test]
    fn only_smooth_nodes_are_written_as_smooth() {
        let mut m = Mesh::new(Rect::new(0.0, 0.0, 60.0, 60.0), 2, 2, Color::BLACK);
        let plain = serde_json::to_string(&m.nodes).expect("json");
        assert!(!plain.contains("smooth"));
        m.set_node_smooth(4, true);
        let text = serde_json::to_string(&m).expect("json");
        assert_eq!(text.matches("\"smooth\":true").count(), 1);
        let back: Mesh = serde_json::from_str(&text).expect("read");
        assert!(back.nodes[4].smooth && !back.nodes[3].smooth);
        // A node that does not exist changes nothing.
        let was = m.clone();
        m.set_node_smooth(99, true);
        assert_eq!(m, was);
    }
}
