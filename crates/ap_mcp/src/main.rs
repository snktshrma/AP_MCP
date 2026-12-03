//! ArduPilot MCP server binary.

use std::sync::Arc;

use anyhow::Context;
use ap_mcp::cli::Cli;
use ap_mcp::param_docs::ParamDocs;
use ap_mcp::server::ApMcpServer;
use ap_mcp::skills::builtin_registry;
use ap_mcp_core::SkillContext;
use ap_mcp_mavlink::MavlinkBackend;
use clap::Parser;
use rmcp::ServiceExt;
use rmcp::transport::stdio;
use tracing_subscriber::EnvFilter;

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let cli = Cli::parse();

    // stdout carries the MCP protocol, so logs go to stderr.
    let filter = EnvFilter::try_new(&cli.log_level)
        .with_context(|| format!("invalid --log-level '{}'", cli.log_level))?;
    tracing_subscriber::fmt()
        .with_env_filter(filter)
        .with_writer(std::io::stderr)
        .with_ansi(false)
        .init();

    let options = cli.mavlink_options().map_err(anyhow::Error::msg)?;
    let backend = MavlinkBackend::spawn(options).context("starting the MAVLink link")?;
    let docs = Arc::new(ParamDocs::new(cli.doc_source()));
    let registry = builtin_registry(docs).context("building the skill registry")?;
    let ctx = SkillContext {
        backend: Arc::new(backend),
        safety: cli.safety(),
        motion_wait: cli.motion_wait(),
    };
    let server = ApMcpServer::new(registry, ctx);

    tracing::info!(
        "ap_mcp {} serving on stdio in the {:?} profile",
        env!("CARGO_PKG_VERSION"),
        cli.safety().profile
    );
    let running = server
        .serve(stdio())
        .await
        .context("starting the MCP server")?;
    running.waiting().await.context("serving MCP")?;
    Ok(())
}
