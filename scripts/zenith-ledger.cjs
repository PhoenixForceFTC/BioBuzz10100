// Headless planner ledger: what the Zenith editor's ledger panel shows for each routine (pieces held, launched,
// collected, hive tips, branch readings), without the desktop app, plus the team checks the editor cannot make
// (doc/ZenithParityAudit.md). Usage: npm run zenith:ledger [-- <auto path or name> ...]  (default: every autos/*.auto.json)
const fs=require('node:fs');
const path=require('node:path');
const {pathToFileURL}=require('node:url');
const {pieceEffects}=require('./zenith-project.cjs');

// The pinned engine from this repository's dependencies (as planTeamDeploy), whatever project root is checked.
const ZENITH=path.resolve(__dirname,'../node_modules/@horizon36596/');
const sum=holds=>Object.values(holds || {}).reduce((a,b)=>a+b,0);
const wrap=rad=>{ let r=rad%(2*Math.PI); if (r <= -Math.PI) r+=2*Math.PI; else if (r > Math.PI) r-=2*Math.PI; return r; };
const deg=rad=>(rad*180/Math.PI).toFixed(0);

async function engine(root) {
  const load=p=>import(pathToFileURL(path.join(ZENITH,p)).href);
  const [{loadProject},{loadAutoAndPlan},{resolveSeason},core]=await Promise.all([
    load('zenith-cli/dist/project.js'),load('zenith-cli/dist/autoLoad.js'),
    load('zenith-seasons/dist/index.js'),load('zenith-core/dist/index.js')]);
  return {project:loadProject(root),loadAutoAndPlan,resolveSeason,runLedger:core.runLedger,conditionTestOf:core.conditionTestOf};
}

/** Every step in run order, branch and parallel members included, keyed by id. */
function stepsById(plan) {
  const out=new Map();
  const visit=steps=>{ for (const step of steps) { out.set(step.id,step); if (step.children) visit(step.children); } };
  visit(plan.steps);
  return out;
}

/** Commands a step runs: its own and its path markers'. */
function commandsOf(step) {
  if (step.kind === 'command') return [{name:step.name,args:step.args || {}}];
  if (step.kind === 'path') return (step.markers || []).map(m=>({name:m.command.name,args:m.command.args || {}}));
  return [];
}

/** One routine's ledger and the team findings for it. */
function reportOne(file, loaded, deps, effects) {
  const {plan,field,robot}=loaded;
  const season=deps.resolveSeason(field).rules;
  const report={file,season:season.id || null,rows:[],end:[],warnings:[],notes:[]};
  if (season.holds === undefined) {
    report.notes.push('No season plugin on this field: the ledger and every piece check are inert (nothing to compare).');
    return report;
  }
  const run=deps.runLedger(plan,field,season);
  const byId=stepsById(plan);
  const spec=name=>robot.commands.find(c=>c.name === name);
  const deadZone=robot.shooter?.turretDeadZone;
  report.startHolds=season.holds(run.initialState);
  let collectsDeclared=false, intakeStep=null;
  for (const entry of run.entries) {
    const planned=byId.get(entry.stepId), step=planned?.step;
    const heldBefore=sum(season.holds(entry.before)), heldAfter=sum(entry.holds);
    const row={step:entry.stepId,heldBefore,launched:entry.launched,heldAfter,collected:entry.collected,tipped:entry.tipped,
      detail:entry.row?.detail || null,notes:[]};
    if (step?.expect?.collectFrom !== undefined) collectsDeclared=true;
    for (const call of step ? commandsOf(step) : []) {
      const effect=effects.commands.get(call.name), hint=spec(call.name)?.ledger?.launches;
      const power=typeof call.args.power === 'number' ? call.args.power : null;
      if (effect?.intake === 'collect' && (power === null || power > 0)) intakeStep ??= entry.stepId;
      if (effect?.feeds && typeof hint === 'number' && hint > 0 && step.expect?.count === undefined) {
        row.notes.push('launch count ASSUMED: robot.json ledger.launches '+hint+' (a timed feed empties the queue; the robot cannot count balls)');
        if (hint > heldBefore) row.notes.push('the row says launched '+hint+' but the robot holds '+heldBefore+', so '+heldBefore+' leave it; add "expect": {"count": '+heldBefore+'} for an exact row');
      }
    }
    if (entry.branch && !entry.branch.known) {
      row.notes.push('branch on '+entry.branch.condition+' UNREADABLE: the preview takes the then side; the robot decides at run time');
      const hint=entry.branch.condition === 'commandFailed'
        ? ' After a step the preview counts as working, branch on commandSucceeded instead so the preview follows the success path.' : '';
      report.warnings.push({step:entry.stepId,code:'BRANCH_ASSUMED',message:'The preview cannot read "'+entry.branch.condition+'" and takes the then side; the robot picks at run time.'+hint});
    }
    if (step?.kind === 'wait' && step.until !== undefined && deps.conditionTestOf(robot,step.until) === null)
      row.notes.push('wait until '+step.until+' UNREADABLE: the instant sim runs it to its timeoutS');
    if (entry.launched > 0 && deadZone && entry.target && season.targetPoint) {
      const pose=entry.launchPose || planned?.startPose, aim=season.targetPoint(entry.before,entry.target);
      if (pose && aim) {
        const c=Math.cos(pose.headingRad), s=Math.sin(pose.headingRad);
        const px=pose.xIn+deadZone.pivotForwardIn*c-deadZone.pivotLeftIn*s, py=pose.yIn+deadZone.pivotForwardIn*s+deadZone.pivotLeftIn*c;
        const bearing=wrap(Math.atan2(aim.yIn-py,aim.xIn-px)-pose.headingRad);
        if (Math.abs(wrap(bearing-deadZone.centerRad)) < deadZone.halfWidthRad) {
          const message='The target sits '+deg(bearing)+' deg off the nose (CCW), inside the turret dead zone ('
            +deg(deadZone.centerRad-deadZone.halfWidthRad)+' to '+deg(deadZone.centerRad+deadZone.halfWidthRad)
            +' deg, the robot\'s left): the turret stops at the edge and cannot aim. Turn the robot.';
          row.notes.push('TURRET_DEAD_ZONE');
          report.warnings.push({step:entry.stepId,code:'TURRET_DEAD_ZONE',message});
        }
      }
    }
    report.rows.push(row);
  }
  if (intakeStep !== null && !collectsDeclared)
    report.warnings.push({step:intakeStep,code:'COLLECT_UNDECLARED',message:'This routine runs the intake forward, but no step says what it collects (expect.collectFrom), so the ledger collects nothing. The robot cannot count pieces: add "expect": {"collectFrom": "<place>", "count": N} on the step that reaches them.'});
  report.end=run.rows.filter(r=>r.stepId === 'end').map(r=>({label:r.label,detail:r.detail}));
  return report;
}

async function ledgerReport(root, files) {
  root=path.resolve(root);
  const deps=await engine(root), effects=pieceEffects(root);
  const reports=[];
  for (const file of files) {
    const loaded=deps.loadAutoAndPlan(path.resolve(root,file),deps.project);
    if (!loaded.ok) { reports.push({file,error:loaded.findings.map(f=>f.code+': '+f.message).join('; ')}); continue; }
    reports.push(reportOne(file,loaded.loaded,deps,effects));
  }
  return reports;
}

function defaultFiles(root) {
  return fs.readdirSync(path.join(root,'autos')).filter(f=>f.endsWith('.auto.json')).sort().map(f=>'autos/'+f);
}

function print(reports) {
  const words=holds=>Object.entries(holds || {}).filter(([,n])=>n>0).map(([k,n])=>n+' '+k).join(', ') || 'nothing';
  for (const r of reports) {
    console.log('== '+r.file+(r.season ? ' (season '+r.season+')' : ''));
    if (r.error) { console.log('   cannot plan: '+r.error); continue; }
    for (const note of r.notes) console.log('   '+note);
    if (!r.rows.length) continue;
    console.log('   starts holding '+words(r.startHolds));
    for (const row of r.rows) {
      const parts=['held '+row.heldBefore+' -> '+row.heldAfter];
      if (row.launched) parts.push('launched '+row.launched);
      if (row.collected) parts.push('collected '+row.collected.count+' from '+row.collected.containerId);
      if (row.tipped) parts.push('tipped '+row.tipped+' hive');
      console.log('   '+row.step.padEnd(24)+parts.join(', ')+(row.detail ? ' | '+row.detail : ''));
      for (const note of row.notes) console.log('   '+' '.repeat(24)+'- '+note);
    }
    for (const end of r.end) console.log('   end: '+end.label+': '+end.detail);
    for (const w of r.warnings) console.log('   team warning ['+w.step+'] '+w.code+': '+w.message);
  }
}

module.exports={ledgerReport,defaultFiles};

if (require.main === module) {
  const root=path.resolve(__dirname,'..');
  const args=process.argv.slice(2);
  const files=args.length ? args.map(a=>fs.existsSync(path.resolve(root,a)) ? a : 'autos/'+a.replace(/(\.auto\.json)?$/,'.auto.json')) : defaultFiles(root);
  ledgerReport(root,files).then(print).catch(error=>{ console.error(error.message); process.exitCode=1; });
}
