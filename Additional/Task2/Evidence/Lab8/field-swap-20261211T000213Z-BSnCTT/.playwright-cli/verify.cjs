async page => {
  await page.reload();
  const pose = () => page.locator("[data-robot]").evaluateAll(items => items.map(x => x.getAttribute("transform")));
  const starts = await pose();
  const next = page.getByRole("button", {name: "下一步"});
  for (let i = 0; i < 20; i++) {
    const before = await pose();
    await next.click();
    const after = await pose();
    if (after[i%2] === before[i%2] || after[1-i%2] !== before[1-i%2]) throw Error("Wrong robot on release "+(i+1));
  }
  const end = await pose();
  if (end[0] !== starts[1] || end[1] !== starts[0] || !await next.isDisabled()) throw Error("Incomplete swap");
  await page.locator("tbody tr").nth(9).click();
  if (!(await page.locator("#status").innerText()).includes("10 / 20")) throw Error("Wrong midpoint");
  await page.locator("main").screenshot({path:"crossing.png"});
  await page.getByRole("button",{name:"播放"}).click();
  await page.waitForFunction(() => document.querySelector("#slider").value > 10);
  await page.getByRole("button",{name:"暂停"}).click();
  return "20 serial releases verified, peer fixed, swapped endpoints, midpoint screenshot and playback verified.";
}
