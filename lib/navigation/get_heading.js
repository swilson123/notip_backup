// Single source of truth for heading. Every module that needs a heading calls this.
// The Pixhawk compass is NEVER used: it sits in Noah's own magnetic field and reads ~90° off.
//
// Three compasses vote (compass_watch.vote): the HWT905 and the two BNO055 witnesses. The
// witnesses sync to the HWT905 on start; all three take the GPS truth on each RTK calibration.
//   three compasses, HWT905 in the majority → the HWT905 steers (the field-proven compass).
//   three compasses, HWT905 the outlier     → the BNO055s agree with each other and it is farther
//       than disagree_threshold_deg from them (the delivery arm dragging it +138°, a jump its own
//       gyro never felt) — Noah steers by the midpoint of the two that agree.
//   only two compasses available            → Noah steers by the average of the two (a witness
//       offline or still starting, or the HWT905 itself silent). Two cannot say which is wrong.
//   only one compass available              → Noah steers by that one, whichever it is.
//   none                                    → the HWT905's last heading (nothing fresher exists).
var get_heading = function (white_rabbit) {
    const vote = white_rabbit.compass_watch.vote(white_rabbit);
    const source = vote.outlier === 'hwt905' ? 'majority'
        : vote.compasses.length === 2 ? 'pair_average'
        : (vote.compasses.length === 1 && vote.compasses[0].name !== 'hwt905') ? 'single'
        : 'hwt905';

    if (source !== white_rabbit.compass_watch_data.heading_source) {
        white_rabbit.compass_watch_data.heading_source = source;
        const headings = vote.compasses.map(c => `${c.name}=${c.heading.toFixed(1)}`).join(' ');
        const msg = source === 'majority'
            ? `get_heading: HWT905 OUTVOTED — steering by the BNO055s (${headings})`
            : source === 'pair_average'
                ? `get_heading: only two compasses — steering by their average (${headings})`
                : source === 'single'
                    ? `get_heading: only one compass — steering by it (${headings})`
                    : `get_heading: steering by the HWT905 (${headings})`;
        if (white_rabbit.logs && white_rabbit.logs.imu) white_rabbit.logs.imu.log(white_rabbit, msg);
        else console.log(msg);
    }

    if (source === 'hwt905') return (white_rabbit.imu_data && white_rabbit.imu_data.heading) || 0;
    if (source === 'single') return vote.compasses[0].heading;

    // The midpoint of the pair — compass_watch re-anchors an outvoted HWT905 to this once it
    // holds outlier_correct_ms.
    return vote.pair_heading;
};

module.exports = get_heading;
