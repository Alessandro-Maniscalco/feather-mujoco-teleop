import { AccessToken, RoomConfiguration, type VideoGrant } from 'livekit-server-sdk';
import { config } from './config.js';

export async function mintToken(
  identity: string,
  room: string,
  ttlSeconds: number = config.tokenTtlSeconds,
): Promise<string> {
  const at = new AccessToken(config.livekitApiKey, config.livekitApiSecret, {
    identity,
    ttl: ttlSeconds,
  });

  at.addGrant({
    roomJoin: true,
    room,
    canPublish: true,
    canSubscribe: true,
    canPublishData: true,
  } as VideoGrant);
  if (!Number.isInteger(config.minPlayoutDelay) || !Number.isInteger(config.maxPlayoutDelay) ||
      config.minPlayoutDelay < 0 || config.maxPlayoutDelay < config.minPlayoutDelay ||
      config.maxPlayoutDelay > 100 || config.minPlayoutDelay % 10 || config.maxPlayoutDelay % 10) {
    throw new Error('Invalid bounded video playout profile');
  }
  at.roomConfig = new RoomConfiguration({ minPlayoutDelay: config.minPlayoutDelay,
                                        maxPlayoutDelay: config.maxPlayoutDelay });

  return at.toJwt();
}
