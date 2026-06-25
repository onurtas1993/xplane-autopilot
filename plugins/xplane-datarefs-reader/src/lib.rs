use simengine::plugin_api::{Simulation, SimulationContext};
use simengine::simengine_plugin;

use std::collections::HashMap;
use std::net::{SocketAddr, UdpSocket};
use std::time::{Duration, Instant};

const RREF_REQUEST_HEADER: &[u8; 5] = b"RREF\0";
const RREF_RESPONSE_HEADER_NULL: &[u8; 5] = b"RREF\0";
const RREF_RESPONSE_HEADER_COMMA: &[u8; 5] = b"RREF,";

const DATAREF_NAME_LEN: usize = 400;

const XPLANE_ADDR: &str = "127.0.0.1:49000";
const READER_BIND_ADDR: &str = "0.0.0.0:49005";
const REQUEST_HZ: i32 = 60;

#[derive(Clone)]
struct DatarefSpec {
    index: i32,
    output_name: &'static str,
    dataref: &'static str,
}

struct XplaneDatarefsReader {
    ctx: SimulationContext,
    socket: UdpSocket,
    xplane_addr: SocketAddr,
    last_subscribe: Instant,
    values: HashMap<i32, f32>,
    has_logged_first_packet: bool,
    has_entered_running: bool,
}

impl XplaneDatarefsReader {
    fn datarefs() -> Vec<DatarefSpec> {
        vec![
            DatarefSpec {
                index: 1,
                output_name: "altitude_ft",
                dataref: "sim/flightmodel/position/elevation",
            },
            DatarefSpec {
                index: 2,
                output_name: "heading_deg",
                dataref: "sim/flightmodel/position/psi",
            },
            DatarefSpec {
                index: 3,
                output_name: "roll_deg",
                dataref: "sim/flightmodel/position/phi",
            },
            DatarefSpec {
                index: 4,
                output_name: "pitch_deg",
                dataref: "sim/flightmodel/position/theta",
            },
            DatarefSpec {
                index: 5,
                output_name: "airspeed_kt",
                dataref: "sim/flightmodel/position/indicated_airspeed",
            },
            DatarefSpec {
                index: 6,
                output_name: "vertical_speed_fpm",
                dataref: "sim/flightmodel/position/vh_ind_fpm",
            },
        ]
    }

    fn build_rref_request(freq_hz: i32, index: i32, dataref: &str) -> Vec<u8> {
        let mut packet = Vec::with_capacity(5 + 4 + 4 + DATAREF_NAME_LEN);

        packet.extend_from_slice(RREF_REQUEST_HEADER);
        packet.extend_from_slice(&freq_hz.to_le_bytes());
        packet.extend_from_slice(&index.to_le_bytes());

        let mut name = [0u8; DATAREF_NAME_LEN];
        let bytes = dataref.as_bytes();
        let len = bytes.len().min(DATAREF_NAME_LEN - 1);
        name[..len].copy_from_slice(&bytes[..len]);

        packet.extend_from_slice(&name);
        packet
    }

    fn subscribe_all(&self) -> bool {
        let mut ok = true;

        for spec in Self::datarefs() {
            let packet = Self::build_rref_request(REQUEST_HZ, spec.index, spec.dataref);

            if let Err(err) = self.socket.send_to(&packet, self.xplane_addr) {
                ok = false;
                self.ctx.info(format!(
                    "failed to subscribe dataref {}: {}",
                    spec.dataref, err
                ));
            }
        }

        ok
    }

    fn unsubscribe_all(&self) {
        for spec in Self::datarefs() {
            let packet = Self::build_rref_request(0, spec.index, spec.dataref);
            let _ = self.socket.send_to(&packet, self.xplane_addr);
        }
    }

    fn receive_rref_packets(&mut self) {
        let mut buffer = [0u8; 1500];

        loop {
            match self.socket.recv_from(&mut buffer) {
                Ok((size, from)) => {
                    if size < 5 {
                        continue;
                    }

                    let header = &buffer[0..5];

                    if header != RREF_RESPONSE_HEADER_NULL && header != RREF_RESPONSE_HEADER_COMMA {
                        self.ctx.info(format!(
                            "ignoring non-RREF UDP packet from {} header={:?}",
                            from, header
                        ));
                        continue;
                    }

                    if !self.has_logged_first_packet {
                        self.ctx.info(format!(
                            "received first RREF packet: size={} from={} header={:?}",
                            size, from, header
                        ));
                        self.has_logged_first_packet = true;
                    }

                    let mut offset = 5;

                    while offset + 8 <= size {
                        let index = i32::from_le_bytes([
                            buffer[offset],
                            buffer[offset + 1],
                            buffer[offset + 2],
                            buffer[offset + 3],
                        ]);

                        let value = f32::from_le_bytes([
                            buffer[offset + 4],
                            buffer[offset + 5],
                            buffer[offset + 6],
                            buffer[offset + 7],
                        ]);

                        self.values.insert(index, value);
                        offset += 8;
                    }
                }
                Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {
                    break;
                }
                Err(err) => {
                    self.ctx.info(format!("x-plane UDP receive error: {}", err));
                    self.ctx.set_state("_ERROR");
                    break;
                }
            }
        }
    }

    fn publish_outputs(&mut self) {
        for spec in Self::datarefs() {
            let Some(value) = self.values.get(&spec.index).copied() else {
                continue;
            };

            let output_value = match spec.output_name {
                "altitude_ft" => value * 3.280_839_8_f32,
                _ => value,
            };

            self.ctx.set_output_f32(spec.output_name, output_value);
        }
    }
}

impl Simulation for XplaneDatarefsReader {
    fn create(ctx: SimulationContext, _config_json: &str) -> Self {
        let xplane_addr: SocketAddr = match XPLANE_ADDR.parse() {
            Ok(addr) => addr,
            Err(err) => {
                ctx.set_state("_ERROR");
                panic!("invalid XPLANE_ADDR: {err}");
            }
        };

        let socket = match UdpSocket::bind(READER_BIND_ADDR) {
            Ok(socket) => socket,
            Err(err) => {
                ctx.set_state("_ERROR");
                panic!("failed to bind X-Plane RREF reader UDP socket: {err}");
            }
        };

        if let Err(err) = socket.set_nonblocking(true) {
            ctx.set_state("_ERROR");
            panic!("failed to set X-Plane RREF reader socket nonblocking: {err}");
        }

        ctx.info(format!(
            "xplane-datarefs-reader created: bind={} xplane={}",
            READER_BIND_ADDR, XPLANE_ADDR
        ));

        let sim = Self {
            ctx,
            socket,
            xplane_addr,
            last_subscribe: Instant::now() - Duration::from_secs(10),
            values: HashMap::new(),
            has_logged_first_packet: false,
            has_entered_running: false,
        };

        if sim.subscribe_all() {
            sim.ctx.info("RREF subscriptions sent");
            sim.ctx.set_state("_READY");
        } else {
            sim.ctx.set_state("_ERROR");
        }

        sim
    }

    fn step(&mut self, _dt_seconds: f64) {
        if !self.has_entered_running {
            self.ctx.set_state("_RUNNING");
            self.has_entered_running = true;
        }

        if self.last_subscribe.elapsed() >= Duration::from_secs(5) {
            if !self.subscribe_all() {
                self.ctx.set_state("_ERROR");
                return;
            }

            self.last_subscribe = Instant::now();
        }

        self.receive_rref_packets();
        self.publish_outputs();
    }

    fn destroy(&mut self) {
        self.unsubscribe_all();
        self.ctx.info("xplane-datarefs-reader destroyed");
    }
}

simengine_plugin!(XplaneDatarefsReader);