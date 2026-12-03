//! Port of: `include/js8core/network.hpp`
//! Datagram UDP networking abstraction (`UdpChannel`) for JS8Call API and telemetry integrations.

/// Network host address and UDP port pair.
/// Outbound or inbound UDP datagram payload paired with its remote [`Endpoint`].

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

/// Non-blocking UDP socket abstraction for sending and receiving datagrams.
pub trait UdpChannel: Send {
    /// Binds the UDP socket to `endpoint` and begins listening for incoming datagrams.
    fn bind(&mut self, listen_on: &Endpoint) -> bool;
    /// Sends a [`Datagram`] to its target [`Endpoint`].
    fn send(&mut self, datagram: &Datagram) -> bool;
    /// Registers callbacks for incoming datagrams (`on_receive`) and socket errors (`on_error`).
    fn set_handlers(&mut self, on_receive: DatagramHandler, on_error: NetworkErrorHandler);
    /// Closes the UDP socket and stops background receive workers.
    fn close(&mut self);
}
