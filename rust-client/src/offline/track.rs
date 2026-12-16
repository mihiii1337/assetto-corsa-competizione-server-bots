//! Draw the road and the cars from the same world coordinates.
use super::{clock, text, BG, DIM, GOLD, MINT, PANEL, RAIL, RED, TEXT};
use eframe::egui::{
    self, pos2, vec2, Align2, Color32, Painter, Pos2, Rect, Sense, Shape, Stroke, Ui, Vec2,
};
use server_bots_sim::{
    driver::CircuitLine,
    race::{Car, Frame},
};

const GRASS: Color32 = Color32::from_rgb(22, 56, 52);
const TARMAC: Color32 = Color32::from_rgb(54, 67, 75);
const CAR: Color32 = Color32::from_rgb(148, 179, 202);

struct Marker {
    center: [f64; 2],
    normal: Vec2,
    color: Color32,
}

pub(super) struct Map {
    outline: Vec<[f64; 2]>,
    markers: [Marker; 2],
    oval: bool,
    yaw: f64,
    bounds: Rect,
}

impl Map {
    pub(super) fn new(points: Vec<[f64; 2]>, oval: bool, finish_m: f64) -> Result<Self, String> {
        let line = CircuitLine::new(&points)?;
        if points.first() != points.last() || !(0.0..line.length_m()).contains(&finish_m) {
            return Err("Use a closed lap with the timing line on the circuit.".into());
        }
        let markers = [(0., MINT), (finish_m, TEXT)].map(|(distance, color)| {
            let (sin, cos) = line.heading(distance).sin_cos();
            Marker {
                center: line.point(distance),
                normal: vec2(-sin as f32, cos as f32),
                color,
            }
        });

        // Use about one metre per segment regardless of the waypoint spacing.
        // Each six segments give one complete red and white kerb pattern.
        let steps = (line.length_m() / 6.).round() as usize * 6;
        let mut outline: Vec<_> = (0..steps)
            .map(|i| line.point(line.length_m() * i as f64 / steps as f64))
            .collect();
        outline.push(points[0]);

        // Fit a wide panel. Test the start heading and rotations in 10° steps
        // once per lap layout. Subtract the local origin before conversion to f32.
        let (yaw, bounds) = (0..18)
            .map(|i| {
                let yaw = line.heading(0.) + f64::from(i * 10).to_radians();
                let camera = Camera::new(points[0], Pos2::ZERO, 1., yaw);
                let mut bounds = Rect::NOTHING;
                for &point in &outline {
                    bounds.extend_with(camera.project(point));
                }
                (yaw, bounds)
            })
            .min_by(|a, b| a.1.height().total_cmp(&b.1.height()))
            .unwrap();
        Ok(Self {
            outline,
            markers,
            oval,
            yaw,
            bounds,
        })
    }

    fn overview(&self, area: Rect) -> (Camera, Pos2) {
        // The oval has room for the status in the infield. Other courses
        // can cross the centre of the panel, so keep a separate key on the right.
        let key = if self.oval {
            0.
        } else {
            (area.width() * 0.28).clamp(128., 174.)
        };
        let size = self.bounds.size() + Vec2::splat(10.);
        let scale = ((area.width() - key - 32.) / size.x).min((area.height() - 30.) / size.y);
        let center = area.center() - vec2(key * 0.5, 0.);
        let screen = center - self.bounds.center().to_vec2() * scale;
        let camera = Camera::new(self.outline[0], screen, scale, self.yaw);
        let label = if self.oval {
            center
        } else {
            center + vec2(size.x * scale * 0.5 + key * 0.18, 0.)
        };
        (camera, label)
    }

    fn draw_markers(&self, p: &Painter, camera: &Camera, half_width: f32) {
        for marker in &self.markers {
            let at = camera.project(marker.center);
            let normal = camera.forward * marker.normal.x + camera.left * marker.normal.y;
            let shift = normal.normalized() * half_width;
            p.line_segment([at - shift, at + shift], Stroke::new(2_f32, marker.color));
        }
    }

    fn priority(&self, slot: u8, focus: u8) -> usize {
        if slot == focus {
            2
        } else if self.oval && slot == 21 {
            1
        } else {
            0
        }
    }

    fn paint(&self, slot: u8, focus: u8) -> Color32 {
        [CAR, GOLD, MINT][self.priority(slot, focus)]
    }
}

struct Camera {
    origin: [f64; 2],
    screen: Pos2,
    forward: Vec2,
    left: Vec2,
}

impl Camera {
    fn new(origin: [f64; 2], screen: Pos2, scale: f32, yaw: f64) -> Self {
        let (s, c) = (yaw as f32).sin_cos();
        Self {
            origin,
            screen,
            forward: vec2(c, s) * scale,
            left: vec2(s, -c) * scale,
        }
    }
    fn project(&self, p: [f64; 2]) -> Pos2 {
        self.screen
            + self.forward * (p[0] - self.origin[0]) as f32
            + self.left * (p[1] - self.origin[1]) as f32
    }
}

#[test]
fn overview_keeps_the_lap_inside_the_panel_and_clear_of_the_status() {
    use server_bots_sim::{mixed_course::mixed_loop, race};

    let transformed = |scale| {
        mixed_loop()
            .into_iter()
            .map(|[x, y]| [8_000_000. - y * scale, -4_000_000. + x * scale])
            .collect()
    };
    for (points, oval) in [
        (race::outline(), true),
        (mixed_loop(), false),
        (transformed(0.3), false),
        (transformed(9.), false),
    ] {
        let map = Map::new(points.clone(), oval, 100.).unwrap();
        assert_eq!(map.outline.first(), map.outline.last());
        assert_eq!(map.paint(21, 23), if oval { GOLD } else { CAR });
        for size in [vec2(348., 99.), vec2(1200., 188.)] {
            let area = Rect::from_min_size(pos2(12., 66.), size);
            let (camera, label) = map.overview(area);
            let status = if oval {
                Rect::from_center_size(label, vec2(150., 22.))
            } else {
                Rect::from_min_size(label - vec2(0., 36.), vec2(120., 72.))
            };
            assert!(area.contains_rect(status));
            for &point in &points {
                let at = camera.project(point);
                assert!(area.shrink(10.).contains(at));
                assert!(!status.expand(10.).contains(at));
            }
        }
    }
}

#[test]
fn the_timing_marker_follows_the_distance_and_heading_after_a_turn() {
    // Travel 60 m north, then 75 m east to reach the timing line.
    let points = vec![
        [200., -50.],
        [200., 10.],
        [340., 10.],
        [340., -210.],
        [200., -210.],
        [200., -50.],
    ];
    let [signal, timing] = Map::new(points, false, 135.).unwrap().markers;
    assert_eq!(signal.center, [200., -50.]);
    assert!((signal.normal - vec2(-1., 0.)).length() < 1e-6);
    assert_eq!(timing.center, [275., 10.]);
    assert!((timing.normal - vec2(0., 1.)).length() < 1e-6);
}

pub(super) fn view(ui: &mut Ui, area: Rect, course: &Map, frame: &Frame, focus: u8) -> Option<u8> {
    let (pos, selected) = frame
        .cars
        .iter()
        .enumerate()
        .find(|(_, c)| c.slot == focus)?;
    let p = ui.painter_at(area);
    let mini_height = (area.height() * 0.27).clamp(99., 188.);
    let info_height = if area.height() >= 430. { 122. } else { 100. };
    let overview = Rect::from_min_size(area.min, vec2(area.width(), mini_height));
    let info = Rect::from_min_max(pos2(area.left(), area.bottom() - info_height), area.max);
    let detail = Rect::from_min_max(
        pos2(area.left(), overview.bottom() + 9.),
        pos2(area.right(), info.top() - 9.),
    );
    p.rect_filled(overview, 10, PANEL);
    p.rect_filled(info, 10, PANEL);
    let small = map(ui, overview, course, frame, focus);
    let local = follow(ui, detail, course, frame, selected);
    telemetry(&p, info, selected, pos + 1, frame.green_tick.is_some());
    local.or(small)
}

fn map(ui: &mut Ui, area: Rect, course: &Map, frame: &Frame, focus: u8) -> Option<u8> {
    let p = ui.painter_at(area);
    let (camera, label_at) = course.overview(area);
    let line: Vec<_> = course
        .outline
        .iter()
        .step_by(3)
        .map(|&v| camera.project(v))
        .collect();
    let width = (camera.forward.length() * 10.).clamp(5., 9.);
    p.line(line.clone(), Stroke::new(width + 4., BG));
    p.line(line, Stroke::new(width, Color32::from_rgb(68, 89, 102)));
    course.draw_markers(&p, &camera, 8.);
    let label = if frame.finished {
        "Race complete"
    } else if frame.tick <= 3 * super::SECOND {
        "On the grid"
    } else if frame.green_tick.is_none() {
        "Formation lap"
    } else if !frame.cars[0].timing_started {
        "Green signal"
    } else if course.oval
        && frame
            .return_tick
            .is_some_and(|tick| frame.tick - tick < 4 * super::SECOND)
    {
        "#23 back in lane"
    } else if course.oval && frame.pass_tick.is_some() && frame.return_tick.is_none() {
        "#23 passed #21"
    } else if frame.cars[0].finish_ms.is_some() {
        "Leader finished"
    } else if frame.cars[0].laps_ms[0].is_some() {
        "Final lap"
    } else {
        "Lap 1 of 2"
    };
    let font = if area.width() > 520. { 16. } else { 13. };
    if course.oval {
        text(&p, label_at, Align2::CENTER_CENTER, label, font, TEXT);
    } else {
        text(
            &p,
            label_at - vec2(0., 23.),
            Align2::LEFT_CENTER,
            label,
            font,
            TEXT,
        );
        for (y, name, color) in [(3., "Green signal", MINT), (22., "Timing line", TEXT)] {
            let at = label_at + vec2(0., y);
            p.line_segment([at, at + vec2(14., 0.)], Stroke::new(2_f32, color));
            text(&p, at + vec2(21., 0.), Align2::LEFT_CENTER, name, 12., DIM);
        }
    }
    let r = ui.interact(area, ui.id().with("overview"), Sense::click());
    let mouse = r.hover_pos();
    let mut nearest = None;
    let mut distance = 10.;
    for pass in 0..3 {
        for car in &frame.cars {
            if course.priority(car.slot, focus) != pass {
                continue;
            }
            let at = camera.project(car.center);
            if let Some(d) = mouse.map(|m| m.distance(at)).filter(|&d| d < distance) {
                distance = d;
                nearest = Some(car.slot);
            }
            let radius = [3.0, 4.3, 5.7][pass];
            p.circle_filled(at, radius + 1., BG);
            p.circle_filled(at, radius, course.paint(car.slot, focus));
        }
    }
    if let Some(slot) = nearest {
        let clicked = r.clicked();
        r.on_hover_cursor(egui::CursorIcon::PointingHand)
            .on_hover_text(format!("Follow #{slot}"));
        if clicked {
            return Some(slot);
        }
    }
    None
}

fn follow(ui: &mut Ui, r: Rect, course: &Map, frame: &Frame, car: &Car) -> Option<u8> {
    let p = ui.painter_at(r);
    let scale = (r.height() / 21.).min(r.width() / 44.).clamp(6., 18.);
    let origin = r.center() - vec2(r.width() * 0.08, 0.);
    let camera = Camera::new(car.center, origin, scale, car.yaw_rad);
    p.rect_filled(r, 9, GRASS);
    // Clip the segments in the same world frame as the selected car.
    // The 10 m road has two edge strips and 3 m kerb sections.
    let clip = r.expand(8. * scale);
    let screen: Vec<_> = course.outline.iter().map(|&v| camera.project(v)).collect();
    let mut visible = Vec::new();
    let mut kerbs = Vec::new();
    for (k, v) in screen.windows(2).enumerate() {
        if !clip.contains(v[0]) && !clip.contains(v[1]) {
            if !visible.is_empty() {
                road(&p, std::mem::take(&mut visible), scale);
            }
            continue;
        }
        if visible.is_empty() {
            visible.push(v[0]);
        }
        visible.push(v[1]);
        if k % 6 < 3 {
            let normal = (v[1] - v[0]).normalized().rot90();
            for sign in [-1., 1.] {
                let shift = normal * (5.27 * sign * scale);
                kerbs.push([v[0] + shift, v[1] + shift]);
            }
        }
    }
    if !visible.is_empty() {
        road(&p, visible, scale);
    }
    for seg in kerbs {
        p.line_segment(
            seg,
            Stroke::new(0.46 * scale, Color32::from_rgb(218, 96, 75)),
        );
    }
    course.draw_markers(&p, &camera, 5. * scale);
    let mut visible_cars = Vec::new();
    for other in &frame.cars {
        let at = camera.project(other.center);
        if !r.expand(3. * scale).contains(at) {
            continue;
        }
        let relative = (car.yaw_rad - other.yaw_rad) as f32;
        let color = course.paint(other.slot, car.slot);
        vehicle(&p, at, scale, relative, color);
        let (s, c) = relative.sin_cos();
        let extent = vec2(4.8 * c.abs() + 2. * s.abs(), 4.8 * s.abs() + 2. * c.abs()) * scale;
        visible_cars.push((other.slot, Rect::from_center_size(at, extent)));
    }
    // Place the selected number first. Never cover a car to show a number.
    visible_cars.sort_by_key(|(slot, _)| *slot != car.slot);
    let mut used: Vec<_> = visible_cars.iter().map(|(_, body)| *body).collect();
    let mut chosen = None;
    for (slot, body) in visible_cars {
        let at = body.center();
        if !r.contains(at) {
            continue;
        }
        let tag = number_tag(r, body, &used);
        let active = tag.map_or(body, |t| t.union(body)).intersect(r);
        let hit = ui
            .interact(active, ui.id().with(("follow", slot)), Sense::click())
            .on_hover_cursor(egui::CursorIcon::PointingHand);
        if hit.clicked() {
            chosen = Some(slot);
        }
        let Some(tag) = tag else { continue };
        used.push(tag);
        let color = course.paint(slot, car.slot);
        let strong = course.priority(slot, car.slot) > 0 || hit.hovered();
        p.rect_filled(tag, 4, if strong { color } else { BG });
        text(
            &p,
            tag.center(),
            Align2::CENTER_CENTER,
            format!("#{slot}"),
            12.,
            if strong { BG } else { TEXT },
        );
    }
    chosen
}

fn number_tag(view: Rect, body: Rect, used: &[Rect]) -> Option<Rect> {
    if view.width() < 34. {
        return None;
    }
    let x = body.center().x.clamp(view.left() + 17., view.right() - 17.);
    let sides = if body.center().y > view.center().y {
        [1., -1.]
    } else {
        [-1., 1.]
    };
    sides
        .into_iter()
        .map(|side| {
            let y = body.center().y + side * (0.5 * body.height() + 15.);
            Rect::from_center_size(pos2(x, y), vec2(34., 19.))
        })
        .find(|tag| view.contains_rect(*tag) && !used.iter().any(|v| tag.expand(1.).intersects(*v)))
}

#[test]
fn the_selected_car_and_its_rival_keep_separate_labels_during_a_pass() {
    let view = Rect::from_min_size(Pos2::ZERO, vec2(436., 168.));
    let body = Rect::from_center_size(view.center(), vec2(38.4, 16.));
    for separation in [-24., 24.] {
        let other = body.translate(vec2(1., separation));
        let first = number_tag(view, body, &[body, other]).unwrap();
        let second = number_tag(view, other, &[body, other, first]).unwrap();
        assert!(!first.intersects(second));
        for tag in [first, second] {
            assert!(!body.intersects(tag) && !other.intersects(tag));
            assert!(view.contains_rect(tag));
        }
    }
}

fn road(p: &Painter, line: Vec<Pos2>, scale: f32) {
    p.line(
        line.clone(),
        Stroke::new(11. * scale, Color32::from_rgb(214, 221, 213)),
    );
    p.line(line, Stroke::new(10. * scale, TARMAC));
}

// Body dimensions agree with the 4.8 m by 2 m rectangle in the model.
fn vehicle(p: &Painter, at: Pos2, scale: f32, angle: f32, paint: Color32) {
    let (sin, cos) = angle.sin_cos();
    let x = vec2(cos, sin) * scale;
    let y = vec2(-sin, cos) * scale;
    let poly = |shape: &[(f32, f32)], color| {
        p.add(Shape::convex_polygon(
            shape.iter().map(|&(a, b)| at + x * a + y * b).collect(),
            color,
            Stroke::NONE,
        ));
    };
    let block =
        |a: f32, b: f32, c: f32, d: f32, color| poly(&[(a, b), (c, b), (c, d), (a, d)], color);
    block(-2.3, -1., 2.3, 1., BG);
    poly(
        &[
            (-2.34, -0.84),
            (-1.94, -0.96),
            (1.65, -0.96),
            (2.34, -0.65),
            (2.4, 0.),
            (2.34, 0.65),
            (1.65, 0.96),
            (-1.94, 0.96),
            (-2.34, 0.84),
        ],
        paint,
    );
    poly(
        &[
            (-1.5, -0.52),
            (-0.6, -0.77),
            (0.45, -0.78),
            (1.24, -0.6),
            (1.24, 0.6),
            (0.45, 0.78),
            (-0.6, 0.77),
            (-1.5, 0.52),
        ],
        BG,
    );
    block(-0.69, -0.55, 0.43, 0.55, paint);
    block(-2.29, -0.99, -2.06, 0.99, BG);
    for side in [-1., 1.] {
        block(1.92, 0.45 * side, 2.24, 0.72 * side, Color32::WHITE);
        block(-2.38, 0.42 * side, -2.24, 0.79 * side, RED);
    }
}

fn road_value(value: f64, unit: &str) -> String {
    // Suppress the sign when the displayed value rounds to zero.
    if value.abs() < 0.05 {
        format!("0.0 {unit}")
    } else {
        format!("{value:+.1} {unit}")
    }
}

fn telemetry(p: &Painter, r: Rect, car: &Car, rank: usize, green: bool) {
    let left = r.left() + 14.;
    let y = r.top() + 19.;
    let width = r.width() - 28.;
    let wide = width > 530.;
    let rate = car.speed_mps * 3.6;
    let last = car
        .laps_ms
        .into_iter()
        .flatten()
        .last()
        .map(clock)
        .unwrap_or_else(|| "–".into());
    let pos = if !green {
        format!("P{rank}   /   Before green")
    } else if !car.timing_started {
        format!("P{rank}   /   Approaching timing line")
    } else if car.finish_ms.is_some() {
        format!("P{rank}   /   Finished")
    } else {
        format!(
            "P{rank}   /   Lap {} of 2",
            1 + u8::from(car.laps_ms[0].is_some())
        )
    };
    text(
        p,
        pos2(left, y),
        Align2::LEFT_CENTER,
        format!("CAR  #{}", car.slot),
        14.,
        MINT,
    );
    text(
        p,
        pos2(left + width, y),
        Align2::RIGHT_CENTER,
        pos,
        13.,
        DIM,
    );
    let height = if wide {
        "Height from green"
    } else {
        "Rel. height"
    };
    let fields = [
        (0., "km/h", format!("{rate:.1}")),
        (0.145, "Gear", car.gear.to_string()),
        (0.255, "RPM", format!("{:.0}", car.rpm)),
        (0.40, "Grade", road_value(car.grade * 100., "%")),
        (0.575, height, road_value(car.elevation_m, "m")),
        (0.80, "Last lap", last),
    ];
    // Keep the columns fixed as the car crosses a crest or completes a lap.
    let size = (width * 0.04).min(r.height() * 0.20);
    let mid = r.top() + r.height() * 0.42;
    for (offset, key, value) in fields {
        let x = left + offset * width;
        text(p, pos2(x, mid), Align2::LEFT_CENTER, value, size, TEXT);
        text(
            p,
            pos2(x, mid + size * 0.5 + 11.),
            Align2::LEFT_CENTER,
            key,
            12.,
            DIM,
        );
    }
    let y = r.bottom() - 14.;
    for (k, (name, v, c)) in [
        ("Gas", car.throttle, MINT),
        ("Brake", car.brake, RED),
        ("Steer", car.steer, GOLD),
    ]
    .into_iter()
    .enumerate()
    {
        let slot_width = (width + 13.) / 3.;
        let x = left + k as f32 * slot_width;
        let label = if name == "Gas" && wide {
            "Throttle"
        } else {
            name
        };

        let number = if k == 2 {
            if v.abs() < 0.005 {
                "0%".to_string()
            } else {
                format!("{}{:.0}%", if v > 0. { "L" } else { "R" }, v.abs() * 100.)
            }
        } else {
            format!("{:.0}%", 100. * v)
        };
        let end = x + slot_width - 13.;
        let start = x + if name == "Gas" && wide { 52. } else { 37. };
        let stop = end - if k == 2 { 41. } else { 35. };
        text(p, pos2(x, y), Align2::LEFT_CENTER, label, 12., DIM);
        text(p, pos2(end, y), Align2::RIGHT_CENTER, number, 12., TEXT);
        if stop > start {
            p.line_segment([pos2(start, y), pos2(stop, y)], Stroke::new(4_f32, RAIL));
            let base = if k == 2 { (start + stop) / 2. } else { start };
            let dx = if k == 2 { -0.5 } else { 1. } * v as f32 * (stop - start);
            p.line_segment([pos2(base, y), pos2(base + dx, y)], Stroke::new(4_f32, c));
            if k == 2 {
                p.circle_filled(pos2(base + dx, y), 3., c);
            }
        }
    }
}
