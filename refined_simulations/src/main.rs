use clap::Parser;
use mujoco_rs_sys::{
    mjr_makeContext, mjr_overlay, mjr_readPixels, mjtCatBit, mjtFont, mjtGridPos, mjvCamera,
    mjvOption, mjvPerturb, mjvScene, mjv_defaultFreeCamera, mjv_defaultOption, mjv_makeScene,
    mjv_updateScene,
    render::{mjrContext, mjrRect, mjr_render},
};
use std::{
    default,
    num::NonZeroU32,
    sync::{Arc, Mutex},
    thread,
    time::Duration,
};

use glium::{
    backend::glutin::simple_window_builder::GliumEventLoop,
    framebuffer::SimpleFrameBuffer,
    glutin::{
        config::ConfigTemplateBuilder,
        context::{ContextApi, ContextAttributesBuilder, NotCurrentGlContext, Version},
        display::GetGlDisplay,
        prelude::GlDisplay,
        surface::{SurfaceAttributesBuilder, WindowSurface},
    },
    texture::{DepthTexture2d, RawImage2d, Texture1dDataSource},
    winit::{
        event::{self, ElementState, Event, KeyEvent, WindowEvent},
        event_loop::EventLoop,
        keyboard::{Key, NamedKey},
        raw_window_handle::HasWindowHandle,
        window::Window,
    },
    Display, Surface,
};

use glutin_winit::DisplayBuilder;

#[derive(Parser, Debug)]
#[command(version, about, long_about=None)]
struct Args {
    // XML file of the robot/actor to load
    #[arg(short, long)]
    xml: String,
}

fn loop_physics(sim: Arc<Mutex<mujoco_rust::Simulation>>, is_simulating: Arc<Mutex<bool>>) {
    loop {
        if *is_simulating.lock().unwrap() {
            sim.lock().unwrap().step();
        } else {
            thread::sleep(Duration::from_millis(1));
        }
    }
}

fn build_mujoco_gl_render_pipeline(
    event_loop: &impl GliumEventLoop,
) -> (glium::winit::window::Window, glium::Display<WindowSurface>) {
    let window_attributes = Window::default_attributes();
    let config_template_builder = ConfigTemplateBuilder::new();
    let display_builder = DisplayBuilder::new().with_window_attributes(Some(window_attributes));

    let (window, gl_config) = event_loop
        .build(display_builder, config_template_builder, |mut configs| {
            // Use the first available configuration
            configs.next().unwrap()
        })
        .unwrap();
    let window = window.unwrap();

    // We need to specially request OpenGL 3.1 for MuJoCo to work
    let window_handle = window.window_handle().unwrap();
    let context_attributes = ContextAttributesBuilder::new()
        .with_context_api(ContextApi::OpenGl(Some(Version { major: 3, minor: 1 })))
        .build(Some(window_handle.into()));

    // Default to 800x600 if the window size is invisible
    let (width, height) = window.inner_size().into();
    let attrs = SurfaceAttributesBuilder::<WindowSurface>::new().build(
        window_handle.into(),
        NonZeroU32::new(width).unwrap(),
        NonZeroU32::new(height).unwrap(),
    );

    // Finally construct the display
    let surface = unsafe {
        gl_config
            .display()
            .create_window_surface(&gl_config, &attrs)
            .unwrap()
    };

    let current_context = Some(unsafe {
        gl_config
            .display()
            .create_context(&gl_config, &context_attributes)
            .expect("Failed to create gl context")
    })
    .unwrap()
    .make_current(&surface)
    .unwrap();
    let display = Display::from_context_surface(current_context, surface).unwrap();

    (window, display)
}

fn main() {
    let args = Args::parse();

    let event_loop = EventLoop::builder()
        .build()
        .expect("Failed to build event loop");
    // Build the rendering window
    let (window, display) = build_mujoco_gl_render_pipeline(&event_loop);

    // Setup MuJoCo
    let model = mujoco_rust::Model::from_xml(args.xml).expect("Failed to load XML!");
    let sim = Arc::new(Mutex::new(mujoco_rust::Simulation::new(model)));

    let mut opt: mjvOption = Default::default();
    let mut cam: mjvCamera = Default::default();
    let pert: mjvPerturb = Default::default();
    // 1000 is the max number of objects
    let mut scn: mjvScene = Default::default();
    unsafe {
        mjv_makeScene(sim.lock().unwrap().model.ptr(), &mut scn, 1000);
    }
    let mut con: mjrContext = Default::default();
    unsafe {
        mjr_makeContext(sim.lock().unwrap().model.ptr(), &mut con, 11);
    }
    unsafe {
        mjv_defaultOption(&mut opt);
        mjv_defaultFreeCamera(sim.lock().unwrap().model.ptr(), &mut cam);
    }

    // Step sim once to make sure data is propagated
    sim.lock().unwrap().step();

    // Simulating flag
    let is_simulating = Arc::new(Mutex::new(false));

    // Start the physics loop
    let sim_clone = sim.clone();
    let is_simulating_clone = is_simulating.clone();
    thread::spawn(move || {
        loop_physics(sim_clone, is_simulating_clone);
    });

    // Start the main rendering loop
    let _ = event_loop.run(move |event, window_target| {
        match event {
            Event::WindowEvent { event, .. } => match event {
                WindowEvent::CloseRequested => window_target.exit(),
                WindowEvent::RedrawRequested => {
                    let window_size = window.inner_size();
                    let viewport = mjrRect {
                        left: 0,
                        bottom: 0,
                        width: window_size.width as i32,
                        height: window_size.height as i32,
                    };

                    let num_pixels: usize = (window_size.width * window_size.height) as usize;

                    let mut rgb_data = vec![0u8; num_pixels * 3];
                    let mut depth_data = vec![0.0f32; num_pixels];

                    let target = display.draw();

                    {
                        let locked_sim = sim.lock().unwrap();
                        let timestamp = format!("Time = {:.3}", locked_sim.state.time());
                        // Need to include \0 end string character as we will send this as a raw C-string
                        let null_str = "\0";
                        unsafe {
                            // Update the camera / scene etc.
                            mjv_updateScene(
                                locked_sim.model.ptr(),
                                locked_sim.state.ptr(),
                                &mut opt,
                                &pert,
                                &mut cam,
                                mjtCatBit::ALL as i32,
                                &mut scn,
                            );
                            // Render to a framebuffer
                            mjr_render(viewport, &mut scn, &con);
                            // Overlay text
                            mjr_overlay(
                                mjtFont::NORMAL as i32,
                                mjtGridPos::TOPLEFT as i32,
                                viewport,
                                timestamp.as_ptr() as *const i8,
                                null_str.as_ptr() as *const i8,
                                &con,
                            );
                            // Copy the framebuffer data to our own RGB array
                            mjr_readPixels(
                                rgb_data.as_mut_ptr(),
                                depth_data.as_mut_ptr(),
                                viewport,
                                &con,
                            );
                        }
                    }

                    let color_image =
                        RawImage2d::from_raw_rgb(rgb_data, (window_size.width, window_size.height));
                    let color_texture: glium::Texture2d =
                        glium::Texture2d::new(&display, color_image).unwrap();
                    color_texture
                        .as_surface()
                        .fill(&target, glium::uniforms::MagnifySamplerFilter::Linear);

                    target.finish().unwrap();
                }
                WindowEvent::KeyboardInput { event, .. } => {
                    if event.logical_key == NamedKey::Space {
                        if event.state.is_pressed() {
                            let mut locked_value = is_simulating.lock().unwrap();
                            *locked_value = !*locked_value;
                        }
                    } else if event.logical_key == NamedKey::Escape {
                        if event.state.is_pressed() {
                            window_target.exit();
                        }
                    }
                }
                _ => {}
            },
            // Request redraw to have continuous rendering
            Event::AboutToWait => {
                window.request_redraw();
            }
            _ => {}
        }
    });
}
