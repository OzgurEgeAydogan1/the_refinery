use super::physics_world::PhysicsWorld;
use crate::traits::world_traits::*;

use three_d::*;

use crate::traits::node_traits::*;

use std::cell::RefCell;
use std::rc::Rc;

use std::time::Instant;

pub struct RenderWorld {
    physics_world: PhysicsWorld,
    render_capables: Vec<Rc<RefCell<dyn RenderNode>>>,

    // We need to store this until we call the main render loop, at which
    // point we move it into the main rendering loop until the end of
    // the program
    window: Option<Window>,
    context: Context,
    camera: Camera,
    lights: Vec<Box<dyn Light>>,
    control: FlyControl,

    background_color: ClearState,
}

impl RenderWorld {
    pub fn new() -> Self {
        let window = Window::new(WindowSettings {
            title: "Empty World".to_string(),
            ..Default::default()
        })
        .unwrap();
        let context = window.gl();
        let camera = Camera::new_perspective(
            window.viewport(),
            vec3(0.0, 2.0, 5.0),
            vec3(0.0, 0.0, 0.0),
            vec3(0.0, 1.0, 0.0),
            degrees(45.),
            0.1,
            100.0,
        );

        let directional_light = DirectionalLight::new(
            &context,
            2.0,
            Srgba::WHITE,
            &vec3(-0.2, -1.0, -0.2).normalize(),
        );

        let lights: Vec<Box<dyn Light>> = vec![Box::new(directional_light)];

        let control = FlyControl::new(0.01);

        let background_color = ClearState::color_and_depth(0.1, 0.2, 0.3, 1.0, 1.0);

        Self {
            physics_world: PhysicsWorld::new(),
            render_capables: Vec::new(),
            window: Some(window),
            context,
            camera,
            lights,
            control,
            background_color,
        }
    }

    pub fn new_with_parameters(
        physics_world: PhysicsWorld,
        camera: Camera,
        lights: Vec<Box<dyn Light>>,
        control: FlyControl,
        background_color: ClearState,
    ) -> RenderWorld {
        let window = Window::new(WindowSettings {
            title: "Empty World".to_string(),
            ..Default::default()
        })
        .unwrap();
        let context = window.gl();

        Self {
            physics_world,
            render_capables: Vec::new(),
            window: Some(window),
            context,
            camera,
            lights,
            control,
            background_color,
        }
    }

    pub fn world(&mut self) -> &mut PhysicsWorld {
        &mut self.physics_world
    }

    pub fn context(&self) -> &Context {
        &self.context
    }
}

impl World for RenderWorld {
    fn update_physics(&mut self, dt: f32) {
        self.physics_world.update_physics(dt);
    }

    fn add_node<N: Node + 'static>(&mut self, node: N) -> WorldBuilder<N, Self> {
        let rc_node;
        {
            let builder = self.physics_world.add_node(node);
            rc_node = builder.node;
        }
        WorldBuilder {
            world: self,
            node: rc_node,
        }
    }

    fn add_physics_node<T: PhysicsNode + 'static>(&mut self, node: Rc<RefCell<T>>) {
        self.physics_world.add_physics_node(node);
    }

    fn run_loop(mut self) {
        let mut last = Instant::now();
        if let Some(window) = self.window.take() {
            window.render_loop(move |frame_input| {
                let now = Instant::now();
                let dt = (now - last).as_secs_f32();
                last = now;
                self.update_physics(dt);
                self.render(frame_input)
            });
        }
    }
}

impl WorldWithRendering for RenderWorld {
    fn handle_events(&mut self, events: &mut [Event]) -> bool {
        let handled = self.control.handle_events(&mut self.camera, events);
        handled
    }

    fn add_render_node<T: RenderNode + 'static>(&mut self, node: Rc<RefCell<T>>) {
        self.render_capables.push(node);
    }

    fn render(&mut self, mut frame_input: FrameInput) -> FrameOutput {
        let mut redraw = frame_input.first_frame;
        redraw |= self.camera.set_viewport(frame_input.viewport);
        redraw |= self.handle_events(&mut frame_input.events);
        self.render_capables.iter_mut().for_each(|node| {
            redraw |= node.borrow_mut().prepare_new_frame();
        });

        if redraw {
            frame_input.screen().clear(self.background_color);
            // Collect lights
            let lights: Vec<&dyn Light> = self.lights.iter().map(|x| &**x).collect();
            self.render_capables.iter_mut().for_each(|node| {
                node.borrow_mut()
                    .render(&frame_input.screen(), &self.camera, &lights);
            });
        }
        FrameOutput {
            swap_buffers: redraw,
            ..Default::default()
        }
    }
}
