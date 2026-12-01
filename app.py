import sys, os
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
import numpy as np
import streamlit as st
import plotly.graph_objects as go
import plotly.express as px
from src.robot_parameters import DEFAULT_ROBOT
from src.forward_kinematics import forward_kinematics
from src.inverse_kinematics import inverse_kinematics, solve_ik_candidates
from src.trajectory_planning import cubic_joint_trajectory, cartesian_line_trajectory

st.set_page_config(page_title="RoboLab | 3-DOF Manipulator", page_icon="🤖", layout="wide")
st.markdown('''<style>
.stApp {background:linear-gradient(135deg,#08111f 0%,#0b1729 55%,#101b2f 100%); color:#e6edf7;}
[data-testid="stSidebar"]{background:#07101d;border-right:1px solid #26344b;}
.block-container{padding-top:1.8rem;padding-bottom:2rem;max-width:1500px;}
.hero{padding:1.4rem 1.6rem;border:1px solid #263951;border-radius:18px;background:linear-gradient(110deg,rgba(30,66,111,.45),rgba(13,25,44,.65));margin-bottom:1rem;}
.hero h1{font-size:2.5rem;margin:0;color:#f3f7ff;} .hero p{color:#a9bed8;margin:.4rem 0 0;}
.metric{background:rgba(20,35,55,.8);border:1px solid #30455f;border-radius:14px;padding:1rem 1.1rem;}
.metric-label{font-size:.82rem;color:#9fb3cc;text-transform:uppercase;letter-spacing:.08em;}
.metric-value{font-size:1.7rem;font-weight:700;color:#e9f4ff;margin-top:.3rem;}
.section{font-size:1.4rem;font-weight:700;margin:1.1rem 0 .6rem;color:#e8f1ff;}
div[data-testid="stMetric"]{background:rgba(20,35,55,.8);padding:14px;border:1px solid #30455f;border-radius:14px;}
.stButton>button{border-radius:10px;}
</style>''', unsafe_allow_html=True)

P=DEFAULT_ROBOT

def plot_arm(points, target=None, extra=None):
    fig=go.Figure()
    pts=np.asarray(points)
    fig.add_trace(go.Scatter3d(x=pts[:,0],y=pts[:,1],z=pts[:,2],mode='lines+markers',line=dict(width=9,color='#39b8ff'),marker=dict(size=7,color='#b7e6ff'),name='Manipulator'))
    fig.add_trace(go.Scatter3d(x=[0],y=[0],z=[P.base_height],mode='markers',marker=dict(size=8,color='#f59e0b'),name='Shoulder'))
    if target is not None: fig.add_trace(go.Scatter3d(x=[target[0]],y=[target[1]],z=[target[2]],mode='markers',marker=dict(size=8,color='#ff526b',symbol='x'),name='Target'))
    if extra is not None:
        ex=np.asarray(extra)
        fig.add_trace(go.Scatter3d(x=ex[:,0],y=ex[:,1],z=ex[:,2],mode='markers',marker=dict(size=2,color='#7cddaa',opacity=.35),name='Workspace samples'))
    reach=P.base_height+P.maximum_reach
    fig.update_layout(height=520,margin=dict(l=0,r=0,t=20,b=0),paper_bgcolor='rgba(0,0,0,0)',plot_bgcolor='rgba(0,0,0,0)',font_color='#dbe8f7',legend=dict(bgcolor='rgba(0,0,0,0)'),scene=dict(xaxis=dict(title='X (m)',backgroundcolor='#0c192a',gridcolor='#31435a',range=[-reach,reach]),yaxis=dict(title='Y (m)',backgroundcolor='#0c192a',gridcolor='#31435a',range=[-reach,reach]),zaxis=dict(title='Z (m)',backgroundcolor='#0c192a',gridcolor='#31435a',range=[0,reach]),aspectmode='cube'))
    return fig

def workspace_sample(n=1500):
    rng=np.random.default_rng(12)
    q1=rng.uniform(-np.pi,np.pi,n);q2=rng.uniform(np.deg2rad(-90),np.deg2rad(90),n);q3=rng.uniform(np.deg2rad(-135),np.deg2rad(135),n)
    return np.array([forward_kinematics([a,b,c])[1][-1] for a,b,c in zip(q1,q2,q3)])

with st.sidebar:
    st.markdown("## 🤖 RoboLab")
    st.caption("3-DOF Manipulator • Simulation Suite")
    page=st.radio("NAVIGATION",["Overview","Interactive Kinematics","Trajectory Lab","Workspace Analysis","Methodology & Limitations"],label_visibility="collapsed")
    st.divider();st.markdown("### Robot configuration")
    st.write(f"Base height: **{P.base_height:.2f} m**")
    st.write(f"Upper link: **{P.link_1:.2f} m**")
    st.write(f"Forearm: **{P.link_2:.2f} m**")
    st.caption("Parameters are editable in the source model.")

st.markdown('<div class="hero"><h1>🤖 3-DOF Robotic Manipulator</h1><p>Design, kinematics, workspace exploration and pick-and-place trajectory simulation</p></div>',unsafe_allow_html=True)

if page=="Overview":
    st.markdown("### Project overview")
    st.write("A lightweight simulation environment for a three-joint yaw–pitch–pitch manipulator, designed to explore target positioning, inverse/forward kinematics and smooth pick-and-place motion planning.")
    cols=st.columns(4)
    for col,label,val in zip(cols,["Degrees of freedom","Total arm length","IK branches","Trajectory planner"],["3","0.65 m","2","Cubic smoothstep"]):
        with col: st.metric(label,val)
    st.markdown("### Problem statement")
    st.info("Pick-and-place systems need repeatable positioning and predictable motion. This project develops a model-based simulation to test reachability, joint configurations and motion trajectories before physical implementation.")
    st.markdown("### Proposed solution")
    c1,c2,c3=st.columns(3)
    c1.markdown("**01 · Model**\n\nYaw-base and two pitch links represented by a geometric kinematic model.")
    c2.markdown("**02 · Solve**\n\nForward kinematics and analytical inverse kinematics with elbow-up/down branches.")
    c3.markdown("**03 · Plan**\n\nJoint-space cubic trajectories and Cartesian waypoint sampling with visualization.")
    st.markdown("### System architecture")
    st.code("User target / joint inputs → IK solver → FK verification → trajectory planner → 3D simulation & metrics",language="text")
    st.markdown("### Default demonstration")
    target=np.array([0.38,0.12,0.52]);q=inverse_kinematics(target,branch="elbow_down");T,pts=forward_kinematics(q)
    a,b=st.columns([1.3,1])
    with a: st.plotly_chart(plot_arm(pts,target),use_container_width=True)
    with b:
        st.metric("Demo target",f"({target[0]:.2f}, {target[1]:.2f}, {target[2]:.2f}) m")
        st.metric("Computed tip",f"({T[0,3]:.3f}, {T[1,3]:.3f}, {T[2,3]:.3f}) m")
        st.metric("Joint solution",f"{np.rad2deg(q).round(1)}°")
        st.caption("Displayed values are generated by the current analytical model.")

elif page=="Interactive Kinematics":
    st.markdown("### Interactive inverse-kinematics playground")
    cols=st.columns(3)
    x=cols[0].slider("Target X (m)",-0.60,0.60,0.38,.01);y=cols[1].slider("Target Y (m)",-0.60,0.60,0.12,.01);z=cols[2].slider("Target Z (m)",0.05,1.00,0.52,.01)
    branch=st.selectbox("IK configuration",["elbow_down","elbow_up"])
    target=np.array([x,y,z])
    try:
        q=inverse_kinematics(target,branch=branch);T,pts=forward_kinematics(q);err=np.linalg.norm(T[:3,3]-target)
        left,right=st.columns([1.4,1])
        with left:st.plotly_chart(plot_arm(pts,target),use_container_width=True)
        with right:
            st.metric("Reachability","Reachable")
            st.metric("Position error",f"{err:.3e} m")
            for i,ang in enumerate(np.rad2deg(q),1):st.metric(f"Joint q{i}",f"{ang:.2f}°")
            st.dataframe({"Coordinate":["X","Y","Z"],"Target (m)":target,"FK result (m)":T[:3,3]},hide_index=True,use_container_width=True)
    except ValueError as e:st.error(f"IK solver: {e}")

elif page=="Trajectory Lab":
    st.markdown("### Pick-and-place trajectory laboratory")
    c=st.columns(3)
    sx=c[0].number_input("Start X",value=.30,min_value=-.6,max_value=.6,step=.01);sy=c[0].number_input("Start Y",value=.10,min_value=-.6,max_value=.6,step=.01);sz=c[0].number_input("Start Z",value=.50,min_value=.05,max_value=1.0,step=.01)
    gx=c[1].number_input("Goal X",value=.38,min_value=-.6,max_value=.6,step=.01);gy=c[1].number_input("Goal Y",value=.12,min_value=-.6,max_value=.6,step=.01);gz=c[1].number_input("Goal Z",value=.52,min_value=.05,max_value=1.0,step=.01)
    duration=c[2].slider("Motion duration (s)",.5,8.,2.,.1);dt=c[2].slider("Time step (s)",.01,.10,.02,.01);b=c[2].selectbox("IK branch",["elbow_down","elbow_up"])
    start=np.array([sx,sy,sz]);goal=np.array([gx,gy,gz])
    try:
        t,xyz,q,qd,qdd=cartesian_line_trajectory(start,goal,P,duration=duration,dt=dt,branch=b)
        _,p=forward_kinematics(q[-1]);fig=plot_arm(p,goal);st.plotly_chart(fig,use_container_width=True)
        st.metric("Trajectory samples",len(t));st.metric("Path distance",f"{np.sum(np.linalg.norm(np.diff(xyz,axis=0),axis=1)):.3f} m")
        charts=st.tabs(["Joint angles","Joint velocity","Joint acceleration","Cartesian path"])
        # Plot each joint as an explicit trace to avoid Plotly Express wide-data length mismatches.
        joint_names=["q1 (base yaw)","q2 (shoulder)","q3 (elbow)"]
        with charts[0]:
            fig_q=go.Figure()
            for j,name in enumerate(joint_names): fig_q.add_trace(go.Scatter(x=t,y=np.rad2deg(q[:,j]),mode="lines",name=name))
            fig_q.update_layout(title="Joint position vs time",xaxis_title="Time (s)",yaxis_title="Angle (deg)")
            st.plotly_chart(fig_q,use_container_width=True)
        with charts[1]:
            fig_qd=go.Figure()
            for j,name in enumerate(joint_names): fig_qd.add_trace(go.Scatter(x=t,y=np.rad2deg(qd[:,j]),mode="lines",name=name))
            fig_qd.update_layout(title="Joint velocity vs time",xaxis_title="Time (s)",yaxis_title="Velocity (deg/s)")
            st.plotly_chart(fig_qd,use_container_width=True)
        with charts[2]:
            fig_qdd=go.Figure()
            for j,name in enumerate(joint_names): fig_qdd.add_trace(go.Scatter(x=t,y=np.rad2deg(qdd[:,j]),mode="lines",name=name))
            fig_qdd.update_layout(title="Joint acceleration vs time",xaxis_title="Time (s)",yaxis_title="Acceleration (deg/s²)")
            st.plotly_chart(fig_qdd,use_container_width=True)
        with charts[3]:
            fig_xyz=go.Figure()
            fig_xyz.add_trace(go.Scatter(x=xyz[:,0],y=xyz[:,1],mode="lines+markers",name="Cartesian path"))
            fig_xyz.add_trace(go.Scatter(x=[start[0],goal[0]],y=[start[1],goal[1]],mode="markers",name="Start / goal"))
            fig_xyz.update_layout(title="XY projection of Cartesian path",xaxis_title="X (m)",yaxis_title="Y (m)")
            st.plotly_chart(fig_xyz,use_container_width=True)
        st.download_button("Download trajectory CSV",data="time_s,x_m,y_m,z_m,q1_deg,q2_deg,q3_deg\n"+"\n".join([f"{ti},{xi},{yi},{zi},{np.rad2deg(ji)[0]},{np.rad2deg(ji)[1]},{np.rad2deg(ji)[2]}" for ti, (xi,yi,zi),ji in zip(t,xyz,q)]),file_name="trajectory.csv",mime="text/csv")
    except ValueError as e:st.error(f"Trajectory generation failed: {e}")

elif page=="Workspace Analysis":
    st.markdown("### Reachable workspace sampling")
    n=st.slider("Sample count",500,5000,1800,100);pts=workspace_sample(n)
    st.plotly_chart(plot_arm([[0,0,0],[0,0,P.base_height]],extra=pts),use_container_width=True)
    cols=st.columns(3);cols[0].metric("Samples",len(pts));cols[1].metric("Max sampled radial distance",f"{np.max(np.hypot(pts[:,0],pts[:,1])):.3f} m");cols[2].metric("Max sampled height",f"{pts[:,2].max():.3f} m")
    fig=px.scatter(pts,x=pts[:,0],y=pts[:,2],opacity=.35,labels={"x":"X (m)","y":"Z (m)"},title="Workspace X–Z projection")
    fig.update_layout(paper_bgcolor='rgba(0,0,0,0)',plot_bgcolor='rgba(0,0,0,0)',font_color='#dbe8f7')
    st.plotly_chart(fig,use_container_width=True)
    st.caption("Workspace is Monte Carlo sampled from joint-angle ranges; it is not a complete analytic workspace boundary and sampling is not weighted for uniform spatial coverage.")

else:
    st.markdown("### Methodology")
    st.markdown("**Robot topology:** base yaw (q1), shoulder pitch (q2), elbow pitch (q3). The shoulder is elevated above the origin; two links operate in a radial vertical plane.")
    st.markdown("**Forward kinematics:** the position equations propagate the link geometry from joint angles to the end-effector coordinates.")
    st.markdown("**Inverse kinematics:** q1 is solved from target azimuth; q2 and q3 are solved analytically using the two-link geometry. Two elbow configurations are supported.")
    st.markdown("**Trajectory:** Cartesian line waypoints are sampled over time and mapped through IK. The joint-space cubic smoothstep utility is also available in the core package.")
    st.markdown("### Model parameters")
    st.table({"Parameter":["Base height","Link 1","Link 2","q1 range","q2 range","q3 range"],"Value":["0.40 m","0.35 m","0.30 m","−180° to 180°","−90° to 90°","−135° to 135°"]})
    st.warning("Engineering validation status: the current FK point outputs and IK equations are position-consistent in the test cases, but the explicit transform-chain conventions still require a dedicated reconciliation audit. This dashboard is a software simulation—not a hardware controller, collision model, dynamics model, or validated industrial robot model.")
    st.markdown("### Current scope & limitations")
    st.write("• Position kinematics only; no torque, inertia, actuator, or dynamic model.\n• No collision checking or grasp/contact mechanics.\n• Workspace is sampled, not analytically bounded.\n• Cartesian-line IK branch consistency may be affected near singularities.\n• No physical hardware or sensor validation.")

st.markdown("---")
st.caption("RoboLab · 3-DOF Robotic Manipulator Simulation · Research / educational prototype")
