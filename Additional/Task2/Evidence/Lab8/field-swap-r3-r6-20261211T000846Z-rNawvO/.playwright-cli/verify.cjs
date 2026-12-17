async page => {
  const observed = await page.locator("#plan").evaluate(el => JSON.parse(el.textContent));
  const coordinates = () => page.locator("[data-robot]").evaluateAll(nodes => Object.fromEntries(nodes.map(n => [n.dataset.robot,n.getAttribute("transform")])));
  const starts = await coordinates();
  if (!(await page.locator("#routeA").innerText()).includes("R3 → R6") || !(await page.locator("#routeB").innerText()).includes("R6 → R3")) throw Error("Unexpected rooms");
  const next = page.getByRole("button",{name:"下一步"});
  for (const release of observed.releases) {
    const before=await coordinates();
    await next.click();
    const after=await coordinates();
    if (before[release.move]===after[release.move] || before[release.hold]!==after[release.hold]) throw Error("Wrong release "+release.index);
    if (release.index===9) {
      if(Math.abs(release.gap_m-observed.min_peer_m)>1e-8) throw Error("Wrong closest pass");
      await page.locator("main").screenshot({path:"crossing.png"});
    }
  }
  const final=await coordinates();
  if(final.A!==starts.B || final.B!==starts.A || !await next.isDisabled()) throw Error("Incomplete swap");
  return observed.releases.length+" releases verified, including the stationary peer, swapped endpoints and closest pass.";
}
