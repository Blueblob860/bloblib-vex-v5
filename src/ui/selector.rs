use std::pin::Pin;

use vexide::color::Color;

pub type AutoRouteFn<T> = for<'a> fn(&'a mut T) -> Pin<Box<dyn Future<Output = ()> + 'a>>;

pub struct AutoRoute<T> {
    pub name: String,
    pub route_fn: AutoRouteFn<T>,
    pub description: String = String::new(),
    pub bg_color: Color = Color::new(0, 0, 0),
    pub fg_color: Color = Color::new(255, 255, 255),
    pub outline_color: Color = Color::new(100, 100, 100),
}

pub struct AutoCategory<T> {
    pub name: String,
    pub autos: Vec<AutoRoute<T>>,
    pub bg_color: Color = Color::new(0, 0, 0),
    pub fg_color: Color = Color::new(255, 255, 255),
    pub outline_color: Color = Color::new(100, 100, 100),
}