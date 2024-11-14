use three_d::*;

use crate::node_traits::*;

use std::rc::Rc;
use std::cell::RefCell;
use std::time::Instant;

pub trait World {
    fn handle_events(&mut self, events: &mut [Event]) -> bool;

    fn update_physics(&mut self, dt: f32);

    fn add_node<N: Node + 'static>(&mut self, node: N) -> WorldBuilder<N, Self>
        where Self: Sized;

    fn add_physics_node<T: PhysicsNode + 'static>(&mut self, node: Rc<RefCell<T>>);

    fn run_loop(self);
}

pub trait WorldWithRendering {
    fn add_render_node<T: RenderNode + 'static>(&mut self, node: Rc<RefCell<T>>);

    fn render(&mut self, frame_input: FrameInput) -> FrameOutput;
}

pub struct WorldBuilder<'constructor, N: Node + 'static, W: World> {
    world: &'constructor mut W,
    node: Rc<RefCell<N>>
}

impl<'constructor, N: PhysicsNode + 'static, W: World> WorldBuilder<'constructor, N, W> {
    pub fn has_physics(&mut self) -> &mut Self {
        self.world.add_physics_node(self.node.clone());
        self
    }
}

impl<'constructor, N: RenderNode + 'static, W: World + WorldWithRendering> WorldBuilder<'constructor, N, W> {
    pub fn has_rendering(&mut self) -> &mut Self {
        self.world.add_render_node(self.node.clone());
        self
    }
}

pub struct RenderWorld {
    all_nodes: Vec<Rc<RefCell<dyn Node>>>,
    render_capables: Vec<Rc<RefCell<dyn RenderNode>>>,
    physics_capables: Vec<Rc<RefCell<dyn PhysicsNode>>>,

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
        }).unwrap();
        let context = window.gl();
        let camera = Camera::new_perspective(
            window.viewport(),
            vec3(0.0, 2.0, 5.0),
            vec3(0.0, 0.0, 0.0),
            vec3(0.0, 1.0, 0.0),
            degrees(45.),
            0.1,
            100.0
        );
        
        let directional_light = DirectionalLight::new(
            &context,
            2.0,
            Srgba::WHITE,
            &vec3(-0.2, -1.0, -0.2).normalize()
        );

        let lights: Vec<Box<dyn Light>> = vec![Box::new(directional_light)];

        let control = FlyControl::new(0.01);

        let background_color = ClearState::color_and_depth(0.1, 0.2, 0.3, 1.0, 1.0);

        Self {
            all_nodes: Vec::new(),
            render_capables: Vec::new(),
            physics_capables: Vec::new(),
            window: Some(window),
            context,
            camera,
            lights,
            control,
            background_color,
        }
    }

    pub fn new_with_parameters(
        camera : Camera,
        lights: Vec<Box<dyn Light>>,
        control: FlyControl,
        background_color: ClearState) -> RenderWorld
    {
        let window = Window::new(WindowSettings {
            title: "Empty World".to_string(),
            ..Default::default()
        }).unwrap();
        let context = window.gl();

        Self {
            all_nodes: Vec::new(),
            render_capables: Vec::new(),
            physics_capables: Vec::new(),
            window: Some(window),
            context,
            camera,
            lights,
            control,
            background_color,
        }
    }

    pub fn context(&self) -> &Context {
        &self.context
    }
}

impl World for RenderWorld {
    fn handle_events(&mut self, events: &mut [Event]) -> bool {
        let handled = self.control.handle_events(&mut self.camera, events);
        handled
    }

    fn update_physics(&mut self, dt: f32) {
        self.physics_capables.iter_mut().for_each(|node| {
            node.borrow_mut().update_physics(dt);
        });
    }

    fn add_node<N: Node + 'static>(&mut self, node: N) -> WorldBuilder<N, Self> {
        let rc_node = Rc::new(RefCell::new(node));
        self.all_nodes.push(rc_node.clone());
        WorldBuilder {
            world: self,
            node: rc_node,
        }
    }

    fn add_physics_node<T: PhysicsNode + 'static>(&mut self, node: Rc<RefCell<T>>) {
        self.physics_capables.push(node);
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
                node.borrow_mut().render(&frame_input.screen(), &self.camera, &lights);
            });
        }
        FrameOutput {
            swap_buffers: redraw,
            ..Default::default()
        }
    }
}