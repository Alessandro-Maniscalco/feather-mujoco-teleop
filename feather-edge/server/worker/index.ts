import { AccessToken, RoomConfiguration } from 'livekit-server-sdk';

interface Environment {
  LIVEKIT_URL: string;
  LIVEKIT_API_KEY: string;
  LIVEKIT_API_SECRET: string;
  OPERATOR_PASSWORD: string;
  ROOM_NAME: string;
  PHYSICAL_PREVIEW_ROOM?: string;
  PHYSICAL_ROBOT_ROOM?: string;
  PREVIEW_LIVEKIT_URL?: string;
  PREVIEW_LIVEKIT_API_KEY?: string;
  PREVIEW_LIVEKIT_API_SECRET?: string;
  ROBOT_LIVEKIT_URL?: string;
  ROBOT_LIVEKIT_API_KEY?: string;
  ROBOT_LIVEKIT_API_SECRET?: string;
}

const encoder = new TextEncoder();
const attempts = new Map<string, { start: number; count: number }>();
const json = (body: unknown, status = 200) => new Response(JSON.stringify(body), {
  status, headers: { 'Content-Type': 'application/json', 'Cache-Control': 'no-store' },
});

async function equalSecret(candidate: string, expected: string): Promise<boolean> {
  const [left, right] = await Promise.all([candidate, expected].map(async value =>
    new Uint8Array(await crypto.subtle.digest('SHA-256', encoder.encode(value)))));
  let difference = 0;
  for (let i = 0; i < left.length; i++) difference |= left[i] ^ right[i];
  return difference === 0;
}

export default {
  async fetch(request: Request, env: Environment): Promise<Response> {
    const path = new URL(request.url).pathname;
    if (path === '/healthz' && request.method === 'GET') return json({ status: 'ok', service: 'simulation-session' });
    if (path !== '/api/session/token/operator' || request.method !== 'POST') return json({ error: 'not found' }, 404);
    if (!env.LIVEKIT_API_KEY || !env.LIVEKIT_API_SECRET || !env.OPERATOR_PASSWORD || !env.ROOM_NAME) {
      return json({ error: 'service not configured' }, 503);
    }
    // Bounded per-isolate abuse protection, additional to Cloudflare platform limits.
    const now = Date.now();
    const address = request.headers.get('CF-Connecting-IP') ?? 'unknown';
    for (const [key, value] of attempts) if (now - value.start > 60_000) attempts.delete(key);
    const attempt = attempts.get(address) ?? { start: now, count: 0 };
    attempt.count++; attempts.set(address, attempt);
    if (attempt.count > 30 || attempts.size > 4096) return json({ error: 'retry later' }, 429);
    if (Number(request.headers.get('Content-Length') ?? 0) > 4096) return json({ error: 'request too large' }, 413);
    let body: { robot_id?: unknown; password?: unknown };
    try {
      const reader = request.body?.getReader();
      const decoder = new TextDecoder();
      let size = 0, text = '';
      if (reader) {
        while (true) {
          const { value, done } = await reader.read();
          if (done) break;
          size += value.byteLength;
          if (size > 4096) {
            await reader.cancel();
            return json({ error: 'request too large' }, 413);
          }
          text += decoder.decode(value, { stream: true });
        }
      }
      text += decoder.decode();
      body = JSON.parse(text);
    } catch { return json({ error: 'invalid request' }, 400); }
    if (!body || !['carm-sim', 'carm-preview', 'carm-robot'].includes(String(body.robot_id)) || typeof body.robot_id !== 'string' || typeof body.password !== 'string' || body.password.length > 512) {
      return json({ error: 'invalid request' }, 400);
    }
    if (!await equalSecret(body.password, env.OPERATOR_PASSWORD)) return json({ error: 'invalid credentials' }, 401);
    const preview = body.robot_id === 'carm-preview';
    const room = preview ? env.PHYSICAL_PREVIEW_ROOM : body.robot_id === 'carm-robot' ? env.PHYSICAL_ROBOT_ROOM : env.ROOM_NAME;
    if (!room) return json({ error: 'robot route not configured' }, 503);
    const previewBindings = [env.PREVIEW_LIVEKIT_URL, env.PREVIEW_LIVEKIT_API_KEY, env.PREVIEW_LIVEKIT_API_SECRET];
    const separatePreview = preview && previewBindings.some(Boolean);
    if (separatePreview && !previewBindings.every(Boolean)) return json({ error: 'preview service not configured' }, 503);
    const robotBindings = [env.ROBOT_LIVEKIT_URL, env.ROBOT_LIVEKIT_API_KEY, env.ROBOT_LIVEKIT_API_SECRET];
    const separateRobot = body.robot_id === 'carm-robot' && robotBindings.some(Boolean);
    if (separateRobot && !robotBindings.every(Boolean)) return json({ error: 'robot service not configured' }, 503);
    const livekitUrl = separatePreview ? env.PREVIEW_LIVEKIT_URL! : separateRobot ? env.ROBOT_LIVEKIT_URL! : env.LIVEKIT_URL;
    const apiKey = separatePreview ? env.PREVIEW_LIVEKIT_API_KEY! : separateRobot ? env.ROBOT_LIVEKIT_API_KEY! : env.LIVEKIT_API_KEY;
    const apiSecret = separatePreview ? env.PREVIEW_LIVEKIT_API_SECRET! : separateRobot ? env.ROBOT_LIVEKIT_API_SECRET! : env.LIVEKIT_API_SECRET;
    const token = new AccessToken(apiKey, apiSecret, { identity: 'operator', ttl: 1800 });
    token.addGrant({ roomJoin: true, room, canPublish: false, canSubscribe: true, canPublishData: true });
    token.roomConfig = new RoomConfiguration({ minPlayoutDelay: 20, maxPlayoutDelay: 60 });
    return json({ room, token: await token.toJwt(), robot_id: body.robot_id,
                  livekit_url: livekitUrl, expires_at: new Date(now + 1_800_000).toISOString() });
  },
};
