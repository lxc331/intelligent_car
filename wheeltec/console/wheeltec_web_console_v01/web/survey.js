import { SurveyTransfer } from "./survey_transfer.js";
import { RouteCompare } from "./route_compare.js";
import { MapMeasure } from "./map_measure.js";
import { ParkingPreview } from "./parking_preview.js";
import { analysisRoute } from "./analysis_route.js";
import { RoadMarks } from "./road_marks.js";
import { painter } from "./survey_geometry.js";

const el=id=>document.getElementById("survey-"+id);
export class Survey {
  constructor(planner) {
    this.planner=planner;
    const {viewer,bundle:{map_meta:m}}=planner;
    this.viewer=viewer;
    this.meta={format:1,map_version:m.map_version,network_id:m.network_id,
      network_sha256:m.network_sha256,frame:m.frame_id};
    this.marks=new RoadMarks(viewer,this.meta);
    this.parking=new ParkingPreview(viewer,this.marks);
    this.transfer=new SurveyTransfer(planner,this.marks,this.meta);
    this.compare=new RouteCompare(planner,this.marks);
    this.measure=new MapMeasure(viewer);
    this.revision=0;
    for (const id of ["front","rear","reset"]) {
      document.getElementById("traj-"+id).addEventListener(id==="reset"?"click":"change",()=>{
        if (["stop","compare"].includes(this.mode)) this.refresh();
      });
    }
    this.tabs=[...document.querySelectorAll("[data-survey]")];
    for (const tab of this.tabs) tab.onclick=()=>this.open(tab.dataset.survey);
    el("panel").ontoggle=()=>this.open(this.tab||"marks");
    for (const button of planner.modes) button.addEventListener("click",()=>{
      if (this.captures) el("panel").open=false;
    });
    el("panel").hidden=false;
    this.open("marks");
  }
  get mode() { return el("panel").open?this.tab:""; }
  get captures() { return !!this.mode; }
  open(tab) {
    this.tab=tab;
    for (const button of this.tabs) {
      const active=button.dataset.survey===tab;
      button.setAttribute("aria-pressed",active);
      el(button.dataset.survey).hidden=!active;
    }
    if (this.mode==="stop") this.parking.focus();
    this.viewer.hover=null;
    if (["stop","compare"].includes(this.mode)) this.planner.trajectory.setFollow(false);
    this.marks.cancel();
    this.marks.refresh();
    this.refresh();
  }
  async refresh() {
    const revision=++this.revision;
    this.viewer.render();
    if (this.mode==="compare") return this.compare.refresh();
    if (this.mode==="measure") {
      this.measure.data=null;
      this.measure.reset();
      if (!this.planner.plan) return;
      try {
        const data=await analysisRoute(this.planner,this.planner.plan,false);
        if (revision===this.revision) this.measure.data=data;
      } catch(e) { if (revision===this.revision) document.getElementById("ruler-hint").textContent=e.message; }
    }
    if (this.mode==="stop") {
      this.parking.data=null;
      this.parking.refresh();
      document.getElementById("park-entry").textContent="正在计算…";
      try {
        const data=await analysisRoute(this.planner,this.planner.plan);
        if (revision!==this.revision) return;
        this.parking.data=data;
        this.parking.refresh(!data.plan.closed);
      } catch(e) {
        if (revision===this.revision) document.getElementById("park-entry").textContent=e.message;
      }
    }
  }
  begin(p) {
    if (!this.captures) return null;
    return {mode:this.mode,hit:this.mode==="marks"?this.marks.hit(p):null};
  }
  finish(d,p) {
    if (this.mode!==d.survey.mode || (d.moved&&!d.survey.hit)) return;
    if (this.mode==="measure") this.measure.click(p);
    if (this.mode==="marks") this.marks.click(d.survey.hit,p);
  }
  draw() {
    if (!this.mode && !document.getElementById("mark-visible").checked && !this.planner.teaching.selected) return;
    const g=painter(this.viewer);
    this.marks.draw(g,this.mode==="marks");
    if (this.mode==="stop") this.parking.draw(g);
    if (this.mode==="measure") this.measure.draw(g);
    if (this.mode==="compare") this.compare.draw(g);
    this.planner.teaching.draw(g);
    g.done();
  }
}
