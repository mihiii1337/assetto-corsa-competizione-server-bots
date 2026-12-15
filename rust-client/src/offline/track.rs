//! Draw the road and the cars from the same world coordinates.
use super::{clock, text, BG, DIM, GOLD, MINT, PANEL, RAIL, RED, TEXT};
use eframe::egui::{
    self, pos2, vec2, Align2, Color32, Painter, Pos2, Rect, Sense, Shape, Stroke, Ui, Vec2,
};
use server_bots_sim::race::{Car, Frame};

const GRASS: Color32 = Color32::from_rgb(22, 56, 52);
const TARMAC: Color32 = Color32::from_rgb(54, 67, 75);
const CAR: Color32 = Color32::from_rgb(148, 179, 202);

fn paint(slot: u8, focus: u8) -> Color32 {
    if slot == focus {
        MINT
    } else if slot == 21 {
        GOLD
    } else {
        CAR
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

pub(super) fn view(
    ui: &mut Ui,
    area: Rect,
    points: &[[f64; 2]],
    frame: &Frame,
    focus: u8,
) -> Option<u8> {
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
    let small = map(ui, overview, points, frame, focus);
    let local = follow(ui, detail, points, frame, selected);
    telemetry(&p, info, selected, pos + 1, frame.green_tick.is_some());
    local.or(small)
}

fn map(ui: &mut Ui, area: Rect, points: &[[f64; 2]], frame: &Frame, focus: u8) -> Option<u8> {
    let p = ui.painter_at(area);
    let scale = ((area.width() - 42.) / 720.).min((area.height() - 38.) / 120.);
    let camera = Camera::new([-40., 60.], area.center(), scale, 0.);
    let line: Vec<_> = points
        .iter()
        .step_by(3)
        .map(|&v| camera.project(v))
        .chain(std::iter::once(camera.project(points[0])))
        .collect();
    p.line(line.clone(), Stroke::new(13_f32, BG));
    p.line(line, Stroke::new(9_f32, Color32::from_rgb(68, 89, 102)));
    for (x, color) in [(0., MINT), (100., TEXT)] {
        let at = camera.project([x, 0.]);
        p.line_segment(
            [at - vec2(0., 8.), at + vec2(0., 8.)],
            Stroke::new(2_f32, color),
        );
    }
    let label = if frame.finished {
        "Race complete"
    } else if frame.tick <= 3 * super::SECOND {
        "On the grid"
    } else if frame.green_tick.is_none() {
        "Formation lap"
    } else if !frame.cars[0].timing_started {
        "Green signal"
    } else if frame
        .return_tick
        .is_some_and(|tick| frame.tick - tick < 4 * super::SECOND)
    {
        "#23 back in lane"
    } else if frame.pass_tick.is_some() && frame.return_tick.is_none() {
        "#23 passed #21"
    } else if frame.cars[0].finish_ms.is_some() {
        "Leader finished"
    } else if frame.cars[0].laps_ms[0].is_some() {
        "Final lap"
    } else {
        "Lap 1 of 2"
    };
    text(
        &p,
        area.center(),
        Align2::CENTER_CENTER,
        label,
        if scale > 0.7 { 16. } else { 12. },
        TEXT,
    );
    let r = ui.interact(area, ui.id().with("overview"), Sense::click());
    let mouse = r.hover_pos();
    let mut nearest = None;
    let mut distance = 10.;
    for pass in 0..3 {
        for car in &frame.cars {
            let priority = if car.slot == focus {
                2
            } else if car.slot == 21 {
                1
            } else {
                0
            };
            if priority != pass {
                continue;
            }
            let at = camera.project(car.center);
            if let Some(d) = mouse.map(|m| m.distance(at)).filter(|&d| d < distance) {
                distance = d;
                nearest = Some(car.slot);
            }
            let radius = [3.0, 4.3, 5.7][pass];
            p.circle_filled(at, radius + 1., BG);
            p.circle_filled(at, radius, paint(car.slot, focus));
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

fn follow(ui: &mut Ui, r: Rect, points: &[[f64; 2]], frame: &Frame, car: &Car) -> Option<u8> {
    let p = ui.painter_at(r);
    let scale = (r.height() / 21.).min(r.width() / 44.).clamp(6., 18.);
    let origin = r.center() - vec2(r.width() * 0.08, 0.);
    let camera = Camera::new(car.center, origin, scale, car.yaw_rad);
    p.rect_filled(r, 9, GRASS);
    // Clip the segments in the same world frame as the selected car.
    // The 10 m road has two edge strips and 3 m kerb sections.
    let clip = r.expand(8. * scale);
    let screen: Vec<_> = points.iter().map(|&v| camera.project(v)).collect();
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
    // The timing line and green signal are 100 m apart.
    for (x, col) in [(0., MINT), (100., TEXT)] {
        let a = camera.project([x, 5.]);
        let b = camera.project([x, -5.]);
        if clip.contains(a) {
            p.line_segment([a, b], Stroke::new(2_f32, col));
        }
    }
    let mut visible_cars = Vec::new();
    for other in &frame.cars {
        let at = camera.project(other.center);
        if !r.expand(3. * scale).contains(at) {
            continue;
        }
        let relative = (car.yaw_rad - other.yaw_rad) as f32;
        let color = paint(other.slot, car.slot);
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
        let color = paint(slot, car.slot);
        let strong = slot == car.slot || hit.hovered() || slot == 21;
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
    let fields = [
        ("km/h", format!("{rate:.1}")),
        ("Gear", car.gear.to_string()),
        ("RPM", format!("{:.0}", car.rpm)),
        ("Last lap", last),
    ];
    let mid = y + (r.height() - 38.) * 0.42;
    for ((key, value), x) in fields.into_iter().zip([0., 0.25, 0.43, 0.68]) {
        let x = left + x * width;
        text(
            p,
            pos2(x, mid - 5.),
            Align2::LEFT_CENTER,
            value,
            if wide { 25. } else { 19. },
            TEXT,
        );
        text(p, pos2(x, mid + 14.), Align2::LEFT_CENTER, key, 12., DIM);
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
