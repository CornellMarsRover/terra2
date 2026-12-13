import {Vector3 as V} from 'three';

// XYZ in the arm practice scene, Z up. Radii are bounding contact proxies.
const layout = [[.53, -.19, .018], [.60, -.045, .022], [.50, .13, .024]];
const HALF_PAD_LENGTH = .0244, HALF_PAD_WIDTH = .0191;
const ALIGN_TOLERANCE = .005, RELEASE_CLEARANCE = .004;

export function createRockPractice({groundZ = -.45} = {}) {
  const rocks = layout.map(([x,y,radius]) => ({position:[x,y,groundZ+radius],radius,held:false}));
  const velocity = rocks.map(() => 0);
  let held = -1, previousOpening = NaN, offset = null;

  function reset() {
    rocks.forEach((rock,i) => {
      rock.position.splice(0,3,layout[i][0],layout[i][1],groundZ+rock.radius);
      rock.held = false;
    });
    velocity.fill(0);
    held = -1;
    previousOpening = NaN;
    offset = null;
  }

  function step({center,axis,approach,openingM,dt}) {
    if (![center,axis,approach].every(v => v?.length === 3 && v.every(Number.isFinite)) ||
        !Number.isFinite(openingM) || openingM < 0 || !Number.isFinite(dt) || dt < 0) return;
    const grip = new V(...center), side = new V(...axis).normalize(), nose = new V(...approach);
    nose.addScaledVector(side,-nose.dot(side)).normalize();
    if (side.lengthSq() < .99 || nose.lengthSq() < .99) return;
    const across = side.clone().cross(nose);
    const relative = (position) => {
      const delta = new V(...position).sub(grip);
      return [delta.dot(side),delta.dot(nose),delta.dot(across)];
    };
    if (held >= 0 && openingM > 2*rocks[held].radius+RELEASE_CLEARANCE) {
      rocks[held].held = false;
      held = -1;
      offset = null;
    }
    if (held < 0 && openingM < previousOpening) {
      for (const [i,rock] of rocks.entries()) {
        const [lateral,along,cross] = relative(rock.position);
        // Closing must pass the span of a nearly centered rock within both pad faces.
        const pinch = 2*(rock.radius-Math.abs(lateral));
        if (Math.abs(lateral) <= ALIGN_TOLERANCE &&
            Math.abs(along) <= HALF_PAD_LENGTH && Math.abs(cross) <= HALF_PAD_WIDTH &&
            previousOpening > pinch && openingM <= pinch) {
          held = i;
          offset = [lateral,along,cross];
          rock.held = true;
          velocity[i] = 0;
          break;
        }
      }
    }
    previousOpening = openingM;
    dt = Math.min(dt,.05);
    for (const [i,rock] of rocks.entries()) {
      const floor = groundZ+rock.radius;
      if (i === held) {
        const p = grip.clone().addScaledVector(side,offset[0]).addScaledVector(nose,offset[1])
          .addScaledVector(across,offset[2]);
        rock.position.splice(0,3,p.x,p.y,Math.max(floor,p.z));
      } else if (rock.position[2] > floor) {
        rock.position[2] = Math.max(floor,rock.position[2]+velocity[i]*dt-4.905*dt*dt);
        velocity[i] = rock.position[2] > floor ? velocity[i]-9.81*dt : 0;
      }
    }
  }

  return {rocks,reset,step};
}
