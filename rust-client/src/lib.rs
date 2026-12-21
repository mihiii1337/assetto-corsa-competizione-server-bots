//! Display code shared by the launcher and the standalone offline viewer.
pub mod catalog;
pub mod offline;
pub const ICON: &[u8] = include_bytes!("../assets/app.rgba");

pub fn icon() -> eframe::egui::IconData {
    eframe::egui::IconData {
        rgba: ICON.to_vec(),
        width: 64,
        height: 64,
    }
}

pub fn native_options(size: [f32; 2]) -> eframe::NativeOptions {
    let mut options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default()
            .with_inner_size(size)
            .with_min_inner_size([840., 550.])
            .with_icon(icon()),
        ..Default::default()
    };
    if let eframe::egui_wgpu::WgpuSetup::CreateNew(setup) = &mut options.wgpu_options.wgpu_setup {
        setup.instance_descriptor.backends = wgpu::Backends::DX12;
    }
    options
}
