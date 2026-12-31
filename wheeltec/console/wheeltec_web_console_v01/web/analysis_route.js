import { geometry } from "./route_geometry.js";
import { reference } from "./ackermann.js";

// A preview is independent of the editor, its history, and the car route library.
export async function analysisRoute(planner,route,predict=true) {
  if (!route) throw Error("请先选择有效路线");
  const {viewer,network}=planner;
  const {body,status}=await planner.post("/api/routes/preview",{
    network_id:network,nodes:route.nodes,edits:route.edits||{},fill:route.fill===true,
    trajectory:{vehicle_id:planner.vehicle(),predict,bend_assist:false}
  });
  if (status!==200 || !body.trajectory) throw Error(body.reason||"无法计算路线预览");
  const {samples,prediction,model}=body.trajectory;
  const {segments}=geometry(viewer.nodes,viewer.edges,body.nodes,body.edits);
  const ref=reference(segments,samples,model,body.closed);
  const predicted=prediction.map(([index,x,y,yaw,k])=>({index,x,y,yaw,k}));
  return {...ref,predicted,model:{...model,...planner.trajectory.widths},plan:body,segments};
}
