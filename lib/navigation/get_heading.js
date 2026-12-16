// Single source of truth for heading. Every module that needs a heading calls this.
// The Pixhawk compass is NEVER used: it sits in Noah's own magnetic field and reads ~90° off.
//
// Three compasses vote (compass_watch.vote): the HWT905 and the two BNO055 witnesses. The
// witnesses sync to the HWT905 on start; all three sync to the car on undock. The HWT905 is
// the field-proven compass, so it steers whenever it is in the majority. When it is the
// outlier — the BNO055s agree with each other and it is farther than disagree_threshold_deg
// from them (the delivery arm dragging it +138°, a jump its own gyro never felt) — Noah
// steers by the two that agree. Fewer than three fresh, synced compasses
// (a witness offline or still starting) cannot outvote anyone: the HWT905 steers.
var get_heading = function (white_rabbit) {
    const vote = white_rabbit.compass_watch.vote(white_rabbit);
    const outvoted = vote.outlier === 'hwt905';

    if (outvoted !== white_rabbit.compass_watch_data.hwt905_outvoted) {
        white_rabbit.compass_watch_data.hwt905_outvoted = outvoted;
        const headings = vote.compasses.map(c => `${c.name}=${c.heading.toFixed(1)}`).join(' ');
        const msg = outvoted
            ? `get_heading: HWT905 OUTVOTED — steering by the BNO055s (${headings})`
            : `get_heading: HWT905 back in the majority — steering by it again (${headings})`;
        if (white_rabbit.logs && white_rabbit.logs.imu) white_rabbit.logs.imu.log(white_rabbit, msg);
        else console.log(msg);
    }

    if (!outvoted) return (white_rabbit.imu_data && white_rabbit.imu_data.heading) || 0;

    // Circular mean of the two that agree — they are within disagree_threshold_deg of each other.
    const agree = vote.compasses.filter(c => c.name !== 'hwt905');
    return (agree[0].heading + ((agree[1].heading - agree[0].heading + 540) % 360 - 180) / 2 + 360) % 360;
};

module.exports = get_heading;
