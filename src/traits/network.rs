//! Port of: `include/js8core/network.hpp`

#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Endpoint {
    pub host: String,
    pub port: u16,
}

#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Datagram {
    pub destination: Endpoint,
    pub payload: Vec<u8>,
}

pub type DatagramHandler = Box<dyn FnMut(&Endpoint, &[u8]) + Send>;
pub type NetworkErrorHandler = Box<dyn FnMut(&str) + Send>;

pub trait UdpChannel: Send {
    fn bind(&mut self, listen_on: &Endpoint) -> bool;
    fn send(&mut self, datagram: &Datagram) -> bool;
    fn set_handlers(&mut self, on_receive: DatagramHandler, on_error: NetworkErrorHandler);
    fn close(&mut self);
}
