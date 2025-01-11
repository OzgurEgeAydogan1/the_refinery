use clap::Parser;
use mujoco_rs_sys::{mjv_makeScene, mjr_makeContext, mjvScene,
    render::{mjrContext, mjrRect, mjr_render}
};
use std::{cell::RefCell, num::NonZeroU32, rc::Rc, sync::{Arc, Mutex}, thread, time::Duration};

use glium::{
    backend::{glutin::{self, simple_window_builder::GliumEventLoop}, Backend},
    glutin::{config::ConfigTemplateBuilder, context::{ContextApi, ContextAttributesBuilder, NotCurrentGlContext, Version}, display::GetGlDisplay, prelude::GlDisplay, surface::{SurfaceAttributesBuilder, WindowSurface}},
    winit::{event::{Event, WindowEvent}, event_loop::EventLoop, raw_window_handle::HasWindowHandle, window::Window
    }, CapabilitiesSource, Display
};

use glutin_winit::DisplayBuilder;

use takeable_option::Takeable;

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
        }
        else {
            thread::sleep(Duration::from_millis(1));
        }
    }
}

fn build_default_gl_render_pipeline(event_loop: &impl GliumEventLoop)
    -> (glium::winit::window::Window, glium::Display<WindowSurface>)
{
    let window_attributes = Window::default_attributes();
    let config_template_builder = ConfigTemplateBuilder::new();
    let display_builder = DisplayBuilder::new()
        .with_window_attributes(Some(window_attributes));

    let (window, gl_config) = event_loop.build(
            display_builder, config_template_builder, |mut configs| {
            // Use the first available configuration
            configs.next().unwrap()
        })
        .unwrap();
    let window = window.unwrap();

    // We need to specially request OpenGL 3.1 for MuJoCo to work
    let window_handle = window.window_handle().unwrap();
    let context_attributes = ContextAttributesBuilder::new()
        .with_context_api(ContextApi::OpenGl(Some(Version {
            major: 3,
            minor: 1,
        })))
        .build(Some(window_handle.into()));

    // Default to 800x600 if the window size is invisible
    let (width, height) = window.inner_size().into();
    let attrs = SurfaceAttributesBuilder::<WindowSurface>::new()
        .build(window_handle.into(),
            NonZeroU32::new(width).unwrap(),
            NonZeroU32::new(height).unwrap());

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
    println!("1");
    let args = Args::parse();

    let event_loop = EventLoop::builder()
        .build().expect("Failed to build event loop");
    // Build the rendering window
    let (window, display) = build_default_gl_render_pipeline(&event_loop);

    let version = display.get_opengl_version_string();
    let extensions = display.get_extensions();
    println!("Version: {version}");
    if !extensions.gl_arb_framebuffer_object {
        panic!("Does not support GL ARB Framebuffer Object!");
    }
    else {
        println!("Supports GL ARB Framebuffer Object");
    }
    println!("Context loss possibility: {}", display.is_context_loss_possible());

    // Setup MuJoCo
    let model = mujoco_rust::Model::from_xml(args.xml).expect("Failed to load XML!");
    let sim = Arc::new(Mutex::new(mujoco_rust::Simulation::new(model)));
    // 1000 is the max number of objects
    let mut scn: mjvScene = Default::default();
    unsafe {
        mjv_makeScene(sim.lock().unwrap().model.ptr(), &mut scn, 1000);
    }
    let mut con: mjrContext = Default::default();
    unsafe {
        mjr_makeContext(sim.lock().unwrap().model.ptr(), &mut con, 11);
    }

    // Simulating flag
    let is_simulating = Arc::new(Mutex::new(false));

    // Start the physics loop
    let sim_clone = sim.clone();
    let is_simulating_clone = is_simulating.clone();
    thread::spawn(move || {
        loop_physics(sim_clone, is_simulating_clone);
    });

    // Start the main rendering loop
    let _ = event_loop.run(move |event, _| {
        match event {
            Event::WindowEvent{event, ..} => match event {
                WindowEvent::CloseRequested => return,
                WindowEvent::RedrawRequested => {
                    let window_size = window.inner_size();
                    let viewport = mjrRect {
                        left: 0,
                        bottom: 0,
                        width: window_size.width as i32,
                        height: window_size.height as i32,
                    };

                    {
                        let locked_sim = sim.lock().unwrap();
                        let data = locked_sim.state.ptr();
                        unsafe {
                            mjr_render(viewport, &mut scn, &con);
                        }
                    }
                }
                _ => {}
            },
            _ => {}
        }
    });
}
