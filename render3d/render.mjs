import http from 'http';import fs from 'fs';import path from 'path';import puppeteer from 'puppeteer-core';
const [a,b,step]=[+process.argv[2],+process.argv[3],+(process.argv[4]||1)];
const root=path.dirname(new URL(import.meta.url).pathname);
const types={'.html':'text/html','.js':'text/javascript','.json':'application/json','.mjs':'text/javascript'};
const srv=http.createServer((q,r)=>{const u=decodeURIComponent(q.url.split('?')[0]);const p=path.join(root,u==='/'?'index.html':u);fs.readFile(p,(e,d)=>{if(e){r.writeHead(404);r.end();return;}r.writeHead(200,{'content-type':types[path.extname(p)]||'application/octet-stream'});r.end(d);});}).listen(0);
const port=srv.address().port;
const br=await puppeteer.launch({executablePath:process.env.CHROME||'/usr/bin/google-chrome',headless:'new',args:['--no-sandbox','--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader','--ignore-gpu-blocklist','--force-device-scale-factor=1']});
const pg=await br.newPage();await pg.setViewport({width:720,height:1280,deviceScaleFactor:1});
pg.on('pageerror',e=>console.log('PAGEERR',e.message));pg.on('console',m=>{if(m.type()==='error')console.log('CONSOLE',m.text())});
await pg.goto(`http://localhost:${port}/`);await pg.waitForFunction('window.READY===true',{timeout:30000});
fs.mkdirSync(root+'/frames',{recursive:true});
const t0=Date.now();
for(let j=a;j<b;j+=step){if(fs.existsSync(`${root}/frames/f${String(j).padStart(4,"0")}.png`))continue;await pg.evaluate(j=>window.setFrame(j),j);await pg.screenshot({path:`${root}/frames/f${String(j).padStart(4,'0')}.png`});}
console.log('done',a,b,(Date.now()-t0)/1000,'s');
await br.close();srv.close();
