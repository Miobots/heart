// Plays the app for one live view (SIM.H7): connects to the Brain as Synapse, sends
// `view.request`, and prints the URL to open — the robot's stream with the Brain's ticket on it —
// so `curl` can stand in for the phone. Exits non-zero, with the refusal, if there is no view.
//
//   bun app_view.ts <brain ws url> <dev token>
//
// Uses the shared codec from miobots-protocol, checked out beside this repo (as in CI).

import { DeviceRole, Kind, Topics, decode, encode, isLiveView, liveViewUrl, newEnvelope, SequenceCounter } from "../../../../miobots-protocol/src/index.ts";

const [url, token] = Bun.argv.slice(2);
if (!url || !token) {
  console.error("usage: bun app_view.ts <brain ws url> <dev token>");
  process.exit(2);
}

const seq = new SequenceCounter();
const ws = new WebSocket(url);
const fail = (why: string) => {
  console.error(`app_view: ${why}`);
  process.exit(1);
};
setTimeout(() => fail("no answer within 20 s"), 20_000);

ws.onopen = () => {
  const payload = { device_id: "h7-app", token, protocol_version: 1, role: DeviceRole.SYNAPSE };
  ws.send(encode(newEnvelope({ kind: Kind.CMD, topic: Topics.SYS_HELLO, payload, seq })));
};
ws.onmessage = (ev) => {
  const env = decode(String(ev.data)) as { kind: string; topic: string; payload: Record<string, unknown> };
  if (env.topic === Topics.SYS_WELCOME) {
    if (env.payload.accepted !== true) fail(`the Brain refused the app: ${JSON.stringify(env.payload)}`);
    ws.send(encode(newEnvelope({ kind: Kind.CMD, topic: Topics.VIEW_REQUEST, payload: {}, seq })));
  } else if (env.kind === Kind.ACK && env.topic === Topics.VIEW_REQUEST) {
    if (env.payload.accepted !== true || !isLiveView(env.payload.view)) fail(`no view: ${JSON.stringify(env.payload)}`);
    const view = env.payload.view as Parameters<typeof liveViewUrl>[0];
    console.error(`app_view: granted until ${new Date(view.expires_at).toISOString()}`);
    console.log(liveViewUrl(view));
    process.exit(0);
  }
};
ws.onclose = () => fail("the Brain closed the connection");
