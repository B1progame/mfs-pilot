/* Rust app only: pointer light and page entrances. No loop runs while nothing moves. */
(()=>{
  const calm=matchMedia("(prefers-reduced-motion: reduce)");
  const panes=()=>document.querySelectorAll(".glass,.card");
  // there is no updater in the Rust app yet: do not show switches that do nothing
  ["sAuto","bUpd"].forEach(id=>{const row=document.getElementById(id)?.closest(".set");if(row)row.style.display="none";});
  if(calm.matches)return;
  panes().forEach(p=>{
    const l=document.createElement("span");l.className="lgl";l.setAttribute("aria-hidden","true");
    p.classList.add("lg");if(getComputedStyle(p).position==="static")p.classList.add("lgr");
    p.append(l);
  });
  let ev=null;
  document.addEventListener("pointermove",e=>{
    if(!ev)requestAnimationFrame(()=>{
      const p=ev.target.closest?.(".glass,.card");
      if(p){const r=p.getBoundingClientRect();p.style.setProperty("--mx",ev.clientX-r.left+"px");p.style.setProperty("--my",ev.clientY-r.top+"px");}
      ev=null;
    });
    ev=e;
  },{passive:true});
  function enter(){
    let i=0;
    panes().forEach(p=>{
      if(!p.offsetParent)return;
      p.style.setProperty("--i",Math.min(i++,6));
      p.classList.remove("lgin");void p.offsetWidth;p.classList.add("lgin");
    });
  }
  document.addEventListener("animationend",e=>{if(e.animationName==="lgin")e.target.classList.remove("lgin");});
  let page=document.body.dataset.page;
  new MutationObserver(()=>{const now=document.body.dataset.page;if(now!==page){page=now;enter();}}).observe(document.body,{attributes:true,attributeFilter:["data-page"]});
  enter();
})();
