import dotenv from 'dotenv';

dotenv.config();

function getEnv(key: string, fallback?: string): string {
  const value = process.env[key];
  if (value === undefined || value === '') {
    if (fallback !== undefined) return fallback;
    throw new Error(`Missing required environment variable: ${key}`);
  }
  return value;
}

export const config = {
  port: parseInt(getEnv('PORT', '8080'), 10),
  livekitUrl: getEnv('LIVEKIT_URL'),
  livekitApiKey: getEnv('LIVEKIT_API_KEY'),
  livekitApiSecret: getEnv('LIVEKIT_API_SECRET'),
  operatorPassword: getEnv('OPERATOR_PASSWORD'),
  robotCredential: getEnv('ROBOT_CREDENTIAL'),
  tokenTtlSeconds: parseInt(getEnv('TOKEN_TTL_SECONDS', '86400'), 10),
  roomSuffix: getEnv('LIVEKIT_ROOM_SUFFIX', ''),
  minPlayoutDelay: parseInt(getEnv('VIDEO_MIN_PLAYOUT_MS', '20'), 10),
  maxPlayoutDelay: parseInt(getEnv('VIDEO_MAX_PLAYOUT_MS', '60'), 10),
} as const;
