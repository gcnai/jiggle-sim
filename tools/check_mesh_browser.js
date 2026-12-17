// Compares index.html's vertex shader with the Unity port on the real meshes.
//
// 1. dotnet run -c Release --project tools/compare -- tools/out mesh   (writes tools/out/mesh_check.json: both
//    models deformed by TissueWarp.DeformVertex with the mesh masks, as Unity does, at 12 recorded moments)
// 2. serve the repository (python -m http.server), open index.html, paste this file into the console and run
//    await checkMesh('tools/out/mesh_check.json')
// Runs the page's own vertex shader (the vs-mesh script, unchanged up to the final transform) with the same node
// displacements and volume correction, reads the deformed positions and normals back from a float texture and
// returns the largest differences per moment.
async function checkMesh(url, doubleInputs = false) {   // doubleInputs: C#'s rest normals and mask gradients instead of the page's
  const states = await (await fetch(url)).json();
  if (!gl.getExtension('OES_texture_float') || !gl.getExtension('WEBGL_color_buffer_float')) throw new Error('float render targets not supported');
  // the page's vertex shader; its output: the torso-local position or normal of each vertex, one pixel per vertex
  let vs = document.getElementById('vs-mesh').text;
  vs = vs.replace('precision highp float;', 'precision highp float;\nattribute float aIdx;\nuniform vec2 uGrid;\nuniform float uOutN;');
  const tail = vs.indexOf('  vec3 w = uBodyPos + uBodyR * p;');
  if (tail < 0) throw new Error('vs-mesh: final transform not found');
  vs = vs.slice(0, tail) + `  vW = uOutN > 0.5 ? n : p;
  vec2 cell = vec2(mod(aIdx, uGrid.x), floor(aIdx / uGrid.x));
  gl_Position = vec4((cell + 0.5) / uGrid * 2.0 - 1.0, 0.0, 1.0);
  gl_PointSize = 1.0;
}`;
  const fs = 'precision highp float;\nvarying vec3 vW;\nvoid main(){ gl_FragColor = vec4(vW, 1.0); }';
  const sh = (type, src) => { const s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s); if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s)); return s; };
  const prog = gl.createProgram();
  gl.attachShader(prog, sh(gl.VERTEX_SHADER, vs)); gl.attachShader(prog, sh(gl.FRAGMENT_SHADER, fs));
  gl.linkProgram(prog);
  if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(prog));
  const U = n => gl.getUniformLocation(prog, n);
  const results = [];
  for (const st of states) {
    if (MODEL.id !== st.model) setModel(st.model);
    const nV = MESH.nV, W = 256, H = Math.ceil(nV / W);
    const buf = (data, n, loc) => {
      const b = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, b); gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
      const l = gl.getAttribLocation(prog, loc); if (l < 0) return b;
      gl.enableVertexAttribArray(l); gl.vertexAttribPointer(l, n, gl.FLOAT, false, 0, 0); return b;
    };
    gl.useProgram(prog);
    const mask = new Float32Array(4 * nV); for (let i = 0; i < 4 * nV; i++) mask[i] = MESH.mask[i] / 255;
    const idx = new Float32Array(nV); for (let i = 0; i < nV; i++) idx[i] = i;
    const inN = doubleInputs ? new Float32Array(st.inN) : MESH.nrm, inG0 = doubleInputs ? new Float32Array(st.inG0) : MESH.g0, inG1 = doubleInputs ? new Float32Array(st.inG1) : MESH.g1;
    const bufs = [buf(MESH.pos, 3, 'aPos'), buf(inN, 3, 'aNrm'), buf(mask, 4, 'aMask'), buf(inG0, 3, 'aG0'), buf(inG1, 3, 'aG1'), buf(idx, 1, 'aIdx')];
    gl.uniform3fv(U('uL'), st.uL); gl.uniform3fv(U('uR'), st.uR);
    gl.uniform4fv(U('uRipple'), st.uRipple);
    gl.uniform4fv(U('uVK0'), st.uVK0); gl.uniform4fv(U('uVK1'), st.uVK1);
    gl.uniform3fv(U('uC0'), st.uC0); gl.uniform3fv(U('uC1'), st.uC1); gl.uniform3fv(U('uE'), st.uE);
    gl.uniform1f(U('uZF'), st.uZF); gl.uniform1f(U('uBS'), st.uBS); gl.uniform2f(U('uGrid'), W, H);
    const tex = gl.createTexture(); gl.bindTexture(gl.TEXTURE_2D, tex);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, W, H, 0, gl.RGBA, gl.FLOAT, null);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST); gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    const fb = gl.createFramebuffer(); gl.bindFramebuffer(gl.FRAMEBUFFER, fb);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, tex, 0);
    gl.viewport(0, 0, W, H); gl.disable(gl.DEPTH_TEST); gl.disable(gl.BLEND); gl.disable(gl.CULL_FACE);
    const read = outN => {
      gl.uniform1f(U('uOutN'), outN);
      gl.clearColor(0, 0, 0, 0); gl.clear(gl.COLOR_BUFFER_BIT);
      gl.drawArrays(gl.POINTS, 0, nV);
      const px = new Float32Array(4 * W * H); gl.readPixels(0, 0, W, H, gl.RGBA, gl.FLOAT, px);
      return px;
    };
    const P = read(0), N = read(1);
    let eP = 0, eN = 0, worst = -1, worstN = -1, moved = 0, nan = 0; const angs = [];
    for (let v = 0; v < nV; v++) {
      if (P[4 * v + 3] !== 1) { nan++; continue; }
      const dp = Math.hypot(P[4 * v] - st.pos[3 * v], P[4 * v + 1] - st.pos[3 * v + 1], P[4 * v + 2] - st.pos[3 * v + 2]);
      if (!(dp < 1)) { nan++; continue; }
      if (dp > eP) { eP = dp; worst = v; }
      const a = [N[4 * v], N[4 * v + 1], N[4 * v + 2]], b = [st.nrm[3 * v], st.nrm[3 * v + 1], st.nrm[3 * v + 2]];
      const c = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (Math.hypot(...a) * Math.hypot(...b));
      const ang = Math.acos(Math.min(1, Math.max(-1, c))) * 180 / Math.PI;
      if (ang > eN) { eN = ang; worstN = v; }
      angs.push(ang);
      if (Math.hypot(st.pos[3 * v] - MESH.pos[3 * v], st.pos[3 * v + 1] - MESH.pos[3 * v + 1], st.pos[3 * v + 2] - MESH.pos[3 * v + 2]) > 1e-6) moved++;
    }
    angs.sort((a, b) => a - b);
    const pct = q => +angs[Math.min(angs.length - 1, Math.floor(q * angs.length))].toFixed(4);
    results.push({ model: st.model, moment: `${st.name} t=${st.t.toFixed(3)}`, vertices: nV, moved, maxPos_mm: +(eP * 1000).toFixed(5),
                   maxNormal_deg: +eN.toFixed(4), normal_p99_deg: pct(0.99), normal_p999_deg: pct(0.999), over1deg: angs.filter(a => a > 1).length,
                   worstNormalVertex: worstN, worstNormalMasks: [MESH.mask[4 * worstN], MESH.mask[4 * worstN + 1]], invalid: nan });
    gl.bindFramebuffer(gl.FRAMEBUFFER, null); gl.deleteFramebuffer(fb); gl.deleteTexture(tex);
    for (let l = 0; l < 8; l++) gl.disableVertexAttribArray(l);
    bufs.forEach(b => gl.deleteBuffer(b));
  }
  gl.deleteProgram(prog);
  uploadMesh();                        // give the page its own buffers back
  return results;
}
