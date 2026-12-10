import Fastify from 'fastify';
import cors from '@fastify/cors';
import { config } from './config.js';
import { verifyOperatorPassword, verifyRobotCredential } from './auth.js';
import { mintToken } from './token.js';

const fastify = Fastify({ logger: true });

await fastify.register(cors, {
  origin: true,
  methods: ['POST', 'GET'],
});

function roomForRobot(robotId: string): string {
  return `feather-${robotId}${config.roomSuffix}`;
}

interface TokenRequest {
  robot_id: string;
  password?: string;
  robot_credential?: string;
}

fastify.get('/healthz', async () => ({ status: 'ok' }));

fastify.post<{ Body: TokenRequest }>(
  '/api/session/token/operator',
  async (request, reply) => {
    const { robot_id: robotId, password } = request.body;

    if (!robotId || typeof robotId !== 'string') {
      return reply.status(400).send({ error: 'robot_id is required' });
    }
    if (!password || typeof password !== 'string') {
      return reply.status(400).send({ error: 'password is required' });
    }
    if (!verifyOperatorPassword(password)) {
      return reply.status(401).send({ error: 'invalid credentials' });
    }

    const room = roomForRobot(robotId);
    const token = await mintToken('operator', room);

    return {
      room,
      token,
      robot_id: robotId,
      livekit_url: config.livekitUrl,
      expires_at: new Date(Date.now() + config.tokenTtlSeconds * 1000).toISOString(),
    };
  },
);

fastify.post<{ Body: TokenRequest }>(
  '/api/session/token/robot',
  async (request, reply) => {
    const { robot_id: robotId, robot_credential: credential } = request.body;

    if (!robotId || typeof robotId !== 'string') {
      return reply.status(400).send({ error: 'robot_id is required' });
    }
    if (!credential || typeof credential !== 'string') {
      return reply.status(400).send({ error: 'robot_credential is required' });
    }
    if (!verifyRobotCredential(credential)) {
      return reply.status(401).send({ error: 'invalid credentials' });
    }

    const room = roomForRobot(robotId);
    const token = await mintToken(`ajux-${robotId}`, room);

    return {
      room,
      token,
      robot_id: robotId,
      livekit_url: config.livekitUrl,
      expires_at: new Date(Date.now() + config.tokenTtlSeconds * 1000).toISOString(),
    };
  },
);

fastify.listen({ port: config.port, host: process.env.HOST ?? '0.0.0.0' }, (err) => {
  if (err) {
    fastify.log.error(err);
    process.exit(1);
  }
});
