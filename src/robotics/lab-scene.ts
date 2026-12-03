import type {Vec3} from './model';

export interface SceneBox {
  name: string;
  size: Vec3;
  center: Vec3;
  color: number;
}

export const labBoxes: readonly SceneBox[] = [
  {name: 'floor', size: [2, 2, .02], center: [0, 0, -.01], color: 0x1e2c36},
  {name: 'block_a', size: [.15, .2, .24], center: [.4, 0, .12], color: 0x3e6675},
  {name: 'block_b', size: [.1, .15, .16], center: [.25, .35, .08], color: 0x6d7765},
  {name: 'north_wall', size: [1.5, .04, .4], center: [0, .65, .2], color: 0x314958},
  {name: 'west_wall', size: [.04, 1.5, .4], center: [-.8, 0, .2], color: 0x314958},
  {name: 'east_wall', size: [.04, 1.5, .4], center: [.8, 0, .2], color: 0x314958},
  {name: 'south_wall', size: [1.6, .04, .4], center: [0, -.75, .2], color: 0x314958},
];

export const replayObstacleSize: Vec3 = [.08,.08,.24];
export const replayObstacleColor = 0xe06b43;
