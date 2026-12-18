//! Single-controller harness. Transport tasks own framing and liveness only.
//! All decisions about turns and motion are made by the regular Session.
mod transport;
mod wire;

use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::Arc;

use clap::{Args, ValueEnum};
use serde_json::json;
use tokio::sync::mpsc;
use tokio::task::JoinSet;

use crate::approval::Approver;
use crate::driver::Driver;
use crate::model::Model;
use crate::pack::Pack;
use crate::runner::Event;
use crate::session::{Ctx, Session};

use transport::Transport;
pub(crate) use wire::{Command, Inbox, Message, Wire, nonce};

#[derive(Clone, Copy, PartialEq, ValueEnum)]
enum Approval {
    Tty,
    Host,
}

#[derive(Args)]
pub struct Options {
    /// Bind one authenticated controller on a numeric loopback address.
    #[arg(long, requires="token_file", value_parser=transport::address)]
    listen: Option<SocketAddr>,
    /// Private file containing a random hex Bearer token.
    #[arg(long, requires = "listen")]
    token_file: Option<PathBuf>,
    /// Delegate individual approvals to the host only on simulators.
    #[arg(long, value_enum, default_value = "tty")]
    approval: Approval,
}

impl Options {
    pub fn validate(&self, hardware: bool) -> Result<(), String> {
        if hardware && self.approval == Approval::Host {
            return Err(
                "--hardware-ack requires --approval tty; --approval host is simulator-only".into(),
            );
        }
        Ok(())
    }

    pub async fn run<D: Driver, M: Model, P: Pack>(
        self,
        mut ctx: Ctx<D, P>,
        model: Arc<M>,
        events: mpsc::UnboundedReceiver<Event>,
        robot: &str,
        pack: &str,
        hardware: bool,
    ) -> Result<(), String> {
        self.validate(hardware)?;
        let transport = tokio::select! {
            result = Transport::connect(self.listen, self.token_file.as_deref()) => result.map_err(|e|e.to_string())?,
            _ = tokio::signal::ctrl_c() => return Ok(()),
        };
        let runner = ctx.runner.clone();
        let (inbox, reader, out) = Wire::pair(move || runner.close()).map_err(|e| e.to_string())?;
        let wire = inbox.wire.clone();
        let mut tasks = JoinSet::new();
        transport.start(&mut tasks, wire.clone(), reader, out);
        let heartbeat = wire.clone();
        tasks.spawn(async move { heartbeat.heartbeat().await });
        let signal = wire.clone();
        tasks.spawn(async move {
            let _ = tokio::signal::ctrl_c().await;
            signal.disconnect();
        });
        let host = self.approval == Approval::Host;
        let (approver, proposals) = Approver::supervised(host);
        ctx.approver = approver;
        Arc::get_mut(&mut ctx.log)
            .ok_or("serve requires a private log")?
            .wire = Some(wire.clone());
        wire.send(json!({"type":"hello","version":1,"robot":robot,"pack":pack,"hardware":hardware,
            "approval":if host {"host"} else {"tty"},"ping_ms":wire::PING.as_millis(),"timeout_ms":wire::TIMEOUT.as_millis()}));
        Session::new(Arc::new(ctx), model)
            .serve(events, inbox, proposals, hardware)
            .await
    }
}

#[cfg(test)]
mod tests;
