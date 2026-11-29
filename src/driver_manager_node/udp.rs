use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::time::Duration;

/// How long a receive blocks before its thread checks whether it should stop
/// (`concurrency::BackgroundThread`). Set on the socket with `set_read_timeout`.
pub const RECV_TIMEOUT: Duration = Duration::from_millis(100);

/// A socket for one peer: bound to an ephemeral port on any interface and connected, so `send`
/// needs no address and only the peer's datagrams are received.
pub fn connect(peer: SocketAddr) -> io::Result<UdpSocket> {
    let socket = UdpSocket::bind("0.0.0.0:0")?;
    socket.connect(peer)?;
    Ok(socket)
}

/// Whether a receive failed only because `RECV_TIMEOUT` passed (or a signal interrupted it):
/// nothing to report, the caller goes round its loop again.
pub fn is_timeout(error: &io::Error) -> bool {
    matches!(
        error.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut | io::ErrorKind::Interrupted
    )
}
