const $=s=>document.querySelector(s);
const all=s=>Array.from(document.querySelectorAll(s));
const demo=$('button.video');
demo.onclick=()=>{
 const frame=document.createElement('iframe');
 frame.src='https://www.youtube-nocookie.com/embed/'+demo.dataset.id+'?autoplay=1';
 frame.title=demo.getAttribute('aria-label');
 frame.allow='autoplay; encrypted-media; picture-in-picture';
 frame.allowFullscreen=true;
 const box=document.createElement('div');
 box.className='video';box.append(frame);demo.replaceWith(box);frame.focus();
};
const inputs=all('input'),presets=[[.7,0],[.65,.3],[0,.6],[0,0]];
const clip=x=>Math.max(-1,Math.min(1,x));
const signed=x=>(x>0?'+':'')+x.toFixed(2);
function refresh(){
 const [v,w,a]=inputs.map(i=>Number(i.value));
 const l=clip(v-w),r=clip(v+w);
 $('#v').value=signed(v);$('#w').value=signed(w);$('#a').value=a+'°';
 $('#lo').value=$('#left').textContent=signed(l);
 $('#ro').value=$('#right').textContent=signed(r);
 $('#duty').value=(2.5+a*9.5/180).toFixed(2)+'%';
 $('#camera').setAttribute('transform','rotate('+(a-90)+' 260 140)');
 $('#lbar').setAttribute('d','M128 205v'+(-80*l));
 $('#rbar').setAttribute('d','M392 205v'+(-80*r));
 $('#limit').textContent=Math.abs(v)+Math.abs(w)>1?'Track output limited to ±1':'Both commands within range';
 all('.tabs button').forEach((b,i)=>b.setAttribute('aria-pressed',v===presets[i][0]&&w===presets[i][1]));
}
all('.tabs button').forEach((b,i)=>b.onclick=()=>{
 inputs[0].value=presets[i][0];inputs[1].value=presets[i][1];refresh();
});
inputs.forEach(i=>i.oninput=refresh);
$('#reset').onclick=()=>{inputs.forEach(i=>i.value=i.defaultValue);refresh()};
refresh();
