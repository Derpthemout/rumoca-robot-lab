import {it,expect} from 'vitest';
import {OccupancyMap} from '../src/robotics/mapping';
import {compileStraightRoute,routeMap} from '../src/robotics/route';
function fixture(){const map=new OccupancyMap();map.evidence.fill(-2);return map;}
it('compiles a forward route into equal bounded alternating steps',()=>{const map=fixture(),p=map.plan([0,0],[.075,0],.1),r=compileStraightRoute(p,.1,map);expect(r.steps).toBe(8);expect(r.stride).toBeCloseTo(.0125);expect(r.start).toEqual(p[0]);expect(r.stride*r.steps/2).toBeCloseTo(.05);});
it('rejects turns, backward motion, long paths and undersized clearance',()=>{const m=fixture();expect(()=>compileStraightRoute(m.plan([0,0],[0,.075],.1),.1,m)).toThrow(/straight/);expect(()=>compileStraightRoute(m.plan([0,0],[-.05,0],.1),.1,m)).toThrow();expect(()=>compileStraightRoute(m.plan([0,0],[.2,0],.1),.1,m)).toThrow();expect(()=>compileStraightRoute(m.plan([0,0],[.075,0],.1),.05,m)).toThrow(/radius/);});
it('rejects stale blocked routes and malformed map data',()=>{const m=fixture(),p=m.plan([0,0],[.075,0],.1);m.evidence.fill(0);expect(()=>compileStraightRoute(p,.1,m)).toThrow();expect(()=>routeMap([0])).toThrow();const e=Array(14400).fill(-2);e[3]=NaN;expect(()=>routeMap(e)).toThrow();});
