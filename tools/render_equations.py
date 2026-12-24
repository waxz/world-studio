"""The slides' equations: LaTeX source -> transparent PNG (Computer Modern), size in points in eq.json.
PYTHONPATH=. python tools/render_equations.py docs/group-meeting/media/eq"""
import json, os, sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["mathtext.fontset"]="cm"
I,W,R="#1A1A1A","#FFFFFF","#B01E2D"
T={
"goal":(r"\min_{x}\;\;\left[\,-P(x),\;\;d(x,u^{*}),\;\;C(x)\,\right]",25,W),
"job":(r"P(x)\geq 2\,\mathrm{kg},\quad F(x)\geq 20\,\mathrm{N},\quad R(x)\geq 0.75\,\mathrm{m}",18,W),
"arm":(r"m_{A}(x)\leq m_{A}(x_{0}),\quad \delta(x)\leq\delta(x_{0}),\quad F_{s}(x)\leq F_{s}(x_{0})",18,W),
"cost":(r"C(x)=c_{1}+c_{2}+c_{3}+c_{4}+c_{5}+c_{6}",18,W),
"inner":(r"u^{*}(x)=\mathrm{arg}\,\min_{u}\;d(x,u)",18,W),
"weights":(r"x^{*}=\mathrm{arg}\,\min_{x}\;\sum_{i=1}^{3}\;w_{i}\,\dfrac{f_{i}(x)}{|f_{i}(x_{0})|}\,,\qquad \sum_{i=1}^{3}\;w_{i}=1",17,I),
"payload":(r"P(q)=\max\;m_{L}\quad\mathrm{with}\quad\left|\,M(q)\,\ddot{q}+\tau_{g}(q)+J(q)^{T}m_{L}(a+g)\,\right|\leq\tau_{\mathrm{peak}}",18.5,I),
"sense":(r"F_{s}=\min_{i}\;\dfrac{\tau_{f,i}}{\left|(J^{T}e)_{i}\right|}",16.5,I),
"stop":(r"a_{b}=r\,\dfrac{\tau_{\mathrm{peak}}-|\tau_{g}|}{M_{j}},\qquad d=\dfrac{v^{2}}{2\,a_{b}}",17.5,I),
"hold":(r"\tau=K_{p}\,(q_{s}-q)-K_{d}\,\dot{q}+\tau_{g}(q),\qquad |\tau|\leq\tau_{\mathrm{peak}}",19,I),
"stopmap":(r"d(q,m_{L},v)=\max_{e}\;\max_{t}\;\left\Vert\,J(q)\,\left(q(t)-q_{s}\right)\,\right\Vert",18,I),
"holdload":(r"\tau=K_{p}\,(q_{s}-q)-K_{d}\,\dot{q}+\tau_{g}(q)+m_{L}J^{T}g,\quad |\tau|\leq\tau_{\mathrm{peak}}",18,I),
"vmax":(r"v_{\mathrm{max}}(q,m_{L})=\max\;v\quad\mathrm{with}\quad d(q,m_{L},v)\leq d_{\mathrm{max}}",18,I),
"room":(r"L_{4}\;\geq\;\dfrac{D_{4}+D_{5}}{2}+s,\qquad L_{5}\;\geq\;\dfrac{D_{5}+H_{6}}{2}+s",17,I),
"wlever":(r"r_{4}=L_{4}+L_{5}+L_{\mathrm{hand}}",18,I),
"wload":(r"m_{L}=\dfrac{\tau_{\mathrm{peak}}-\tau_{g4}}{r_{4}\,(g+a)}",18,I),
"wslow":(r"a_{b}=r_{4}\,\dfrac{\tau_{\mathrm{peak}}-\tau_{g4}-m_{L}\,g\,r_{4}}{I_{4}+m_{L}\,r_{4}^{2}},\quad d=\dfrac{v^{2}}{2\,a_{b}}",18,I),
"loadm":(r"\left(M+m_{L}J^{T}J\right)\ddot{q}+\tau_{g}+m_{L}J^{T}g=\tau",18,I),
"sharew":(r"P(q)\geq P_{90}\quad\mathrm{and}\quad d(q,m_{L},v)\leq d_{90}\quad\mathrm{for\;90\,\%\;of\;all}\;\;q\in Z",17,W),
"hit":(r"F_{h}\approx v\,\sqrt{k\,m_{e}}",22,I),
"grad":(r"x_{n+1}=x_{n}-\eta\,\nabla f(x_{n})",23,I),
"evo":(r"G_{n+1}=\mathrm{select}\left(\,G_{n}\cup\mathrm{vary}(G_{n})\,\right)",23,I),
"viol":(r"V(x)=\sum_{j}\;\max\left(0,\;h_{j}(x)\right)",20,I),
"dom":(r"f_{i}(x)\leq f_{i}(y)\;\;\mathrm{for\;all}\;i,\quad f_{i}(x)<f_{i}(y)\;\;\mathrm{for\;one}\;i",17,I),
"crowd":(r"D(x)=\sum_{i}\;\dfrac{f_{i}^{\,\mathrm{next}}-f_{i}^{\,\mathrm{prev}}}{f_{i}^{\,\mathrm{max}}-f_{i}^{\,\mathrm{min}}}",15.5,I),
"child":(r"z=\lambda\,p_{1}+(1-\lambda)\,p_{2}+\varepsilon,\qquad \varepsilon\sim\mathcal{N}(0,\sigma^{2})",19,I)}
out=sys.argv[1]; os.makedirs(out,exist_ok=True); J={}
for k,(t,s,c) in T.items():
    f=plt.figure(figsize=(12,2)); f.text(.02,.4,f"${t}$",fontsize=s,color=c); p=f"{out}/eq_{k}.png"
    f.savefig(p,dpi=400,transparent=True,bbox_inches="tight",pad_inches=.02); plt.close(f)
    from PIL import Image
    w,h=Image.open(p).size; J[k]=dict(tex=t,w=w/400*72,h=h/400*72)
json.dump(J,open(out+"/eq.json","w"),indent=1); print({k:(round(v["w"]),round(v["h"])) for k,v in J.items()})
