// Checks docs/engine.js against the Python-generated fixtures in tests/fixtures/parity.
const test = require('node:test');
const assert = require('node:assert');
const fs = require('fs');
const path = require('path');

const UD = require('../../docs/engine.js');
const dir = path.join(__dirname, '..', 'fixtures', 'parity');
const files = fs.readdirSync(dir).filter((f) => f.endsWith('.json')).sort();
assert.ok(files.length > 0, 'no fixtures found');

let maxDiff = 0;
for (const f of files) {
  test('parity ' + f, () => {
    const fx = JSON.parse(fs.readFileSync(path.join(dir, f), 'utf8'));
    const sol = UD.plan(fx.instance, { arc_step_deg: fx.arc_step_deg });
    const exp = fx.expected;
    assert.strictEqual(sol.feasible, exp.feasible);
    // exact equality: both engines use only correctly rounded IEEE-754 operations (see docs/DESIGN.md)
    assert.strictEqual(sol.cost, exp.cost, 'cost');
    assert.strictEqual(sol.lower_bound, exp.lower_bound, 'lower bound');
    maxDiff = Math.max(maxDiff, Math.abs(sol.cost - exp.cost), Math.abs(sol.lower_bound - exp.lower_bound));
    assert.strictEqual(sol.moves.length, exp.moves.length);
    for (let i = 0; i < sol.moves.length; i++) {
      const a = sol.moves[i], b = exp.moves[i];
      assert.deepStrictEqual([a.start, a.goal, a.kind, a.owner], [b.start, b.goal, b.kind, b.owner], `move ${i}`);
      assert.strictEqual(a.path.length, b.path.length, `move ${i} path length`);
      for (let j = 0; j < a.path.length; j++) {
        assert.strictEqual(a.path[j][0], b.path[j][0], `move ${i} vertex ${j} x`);
        assert.strictEqual(a.path[j][1], b.path[j][1], `move ${i} vertex ${j} y`);
        maxDiff = Math.max(maxDiff, Math.abs(a.path[j][0] - b.path[j][0]), Math.abs(a.path[j][1] - b.path[j][1]));
      }
    }
    for (const k of Object.keys(exp.stats)) assert.strictEqual(sol.stats[k], exp.stats[k], 'stats.' + k);
    const problems = UD.checkSolution(fx.instance, sol);
    assert.deepStrictEqual(problems, []);
    if (exp.schedule) {
      const sched = UD.parallelSchedule(fx.instance, sol);
      assert.deepStrictEqual(sched, exp.schedule, 'parallel schedule start times');
      assert.deepStrictEqual(UD.checkParallelSchedule(fx.instance, sol, sched), []);
    }
  });
}

test('report max difference', () => {
  console.log('max |JS - Python| over all fixtures:', maxDiff);
});
