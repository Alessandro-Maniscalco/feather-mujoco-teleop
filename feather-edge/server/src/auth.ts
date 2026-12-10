import { timingSafeEqual } from 'crypto';
import { config } from './config.js';

function constantTimeCompare(a: string, b: string): boolean {
  const bufA = Buffer.from(a);
  const bufB = Buffer.from(b);
  if (bufA.length !== bufB.length) {
    return false;
  }
  return timingSafeEqual(bufA, bufB);
}

export function verifyOperatorPassword(password: string): boolean {
  return constantTimeCompare(password, config.operatorPassword);
}

export function verifyRobotCredential(credential: string): boolean {
  return constantTimeCompare(credential, config.robotCredential);
}
