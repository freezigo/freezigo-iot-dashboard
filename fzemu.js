// fzemu.js - runs the controller's own compiled firmware (ARMv6-M / Cortex-M0+, STM32G071) to predict what it will do.
// Freezigo IoT dashboard, build B048. No control logic is written here: only the CPU, memory and the hardware edges
// (sensors, inputs, time, LCD pins) are faked. If anything is missing or unknown the run stops with a reason.
//
//   const fw  = loadFirmware(binBytes, baseAddr, symbolMap)     // the exact .bin the board runs + symbols from its .elf
//   const out = predictMain(fw, inputs, { seconds: 600 })        // -> { ok, rows, reason, ... }
//
// symbolMap: { name: [address, size, type] } (type 'F' function, 'O' object, 'N' other)

export const ENGINE = 'FZEMU-1';

const FLASH_BASE = 0x08000000, FLASH_SIZE = 0x20000;       // 128 KB
const RAM_BASE = 0x20000000, RAM_SIZE = 0x20000;           // 36 KB real + room for the emulator's task stacks
const GPIO_LO = 0x50000000, GPIO_HI = 0x50002000;
const EXIT_ADDR = 0xFFFFFFFE;                              // return address of a task / helper call

class Stop extends Error { constructor(msg) { super(msg); this.stop = true; } }

const f32 = new Float32Array(1), u32 = new Uint32Array(f32.buffer);
export const f2u = (x) => { f32[0] = x; return u32[0]; };
export const u2f = (x) => { u32[0] = x >>> 0; return f32[0]; };

// ---------------------------------------------------------------- CPU ----------------------------------------------------------------
export class Cpu {
  constructor() {
    this.flash = new Uint8Array(FLASH_SIZE).fill(0xFF);
    this.ram = new Uint8Array(RAM_SIZE);
    this.fv = new DataView(this.flash.buffer);
    this.rv = new DataView(this.ram.buffer);
    this.r = new Uint32Array(16);            // r[13] = SP, r[14] = LR. PC is this.pc
    this.pc = 0; this.N = 0; this.Z = 0; this.C = 0; this.V = 0;
    this.hookIdx = new Uint16Array(FLASH_SIZE >> 1);   // flash halfword -> hook number + 1
    this.hooks = [];
    this.count = 0;
    this.gpioWrites = 0;
  }
  hook(addr, fn) { const a = (addr & ~1) - FLASH_BASE; if (a < 0 || a >= FLASH_SIZE) return; this.hooks.push(fn); this.hookIdx[a >> 1] = this.hooks.length; }

  // ---- memory ----
  bad(a, what) { throw new Stop(`firmware ${what} 0x${(a >>> 0).toString(16).padStart(8, '0')} (hardware not faked)`); }
  r8(a) {
    a >>>= 0;
    if (a >= RAM_BASE && a < RAM_BASE + RAM_SIZE) return this.ram[a - RAM_BASE];
    if (a >= FLASH_BASE && a < FLASH_BASE + FLASH_SIZE) return this.flash[a - FLASH_BASE];
    if (a >= GPIO_LO && a < GPIO_HI) return 0;
    if (a < FLASH_SIZE) return this.flash[a];
    if (this.hwZero && a >= 0x40000000 && a < 0x50000000) return 0;
    return this.bad(a, 'reads hardware at');
  }
  r16(a) {
    a >>>= 0;
    if (a >= RAM_BASE && a < RAM_BASE + RAM_SIZE - 1) return this.rv.getUint16(a - RAM_BASE, true);
    if (a >= FLASH_BASE && a < FLASH_BASE + FLASH_SIZE - 1) return this.fv.getUint16(a - FLASH_BASE, true);
    if (a >= GPIO_LO && a < GPIO_HI) return 0;
    if (a < FLASH_SIZE - 1) return this.fv.getUint16(a, true);
    if (this.hwZero && a >= 0x40000000 && a < 0x50000000) return 0;
    return this.bad(a, 'reads hardware at');
  }
  r32(a) {
    a >>>= 0;
    if (a >= RAM_BASE && a < RAM_BASE + RAM_SIZE - 3) return this.rv.getUint32(a - RAM_BASE, true);
    if (a >= FLASH_BASE && a < FLASH_BASE + FLASH_SIZE - 3) return this.fv.getUint32(a - FLASH_BASE, true);
    if (a >= GPIO_LO && a < GPIO_HI) return 0;
    if (a < FLASH_SIZE - 3) return this.fv.getUint32(a, true);
    if (this.hwZero && a >= 0x40000000 && a < 0x50000000) return 0;
    return this.bad(a, 'reads hardware at');
  }
  w8(a, v) {
    a >>>= 0;
    if (a >= RAM_BASE && a < RAM_BASE + RAM_SIZE) { this.ram[a - RAM_BASE] = v; return; }
    if (a >= GPIO_LO && a < GPIO_HI) { this.gpioWrites++; return; }
    if (a >= 0x40000000 && a < 0x60000000) return;          // other peripheral writes: ignored (no effect on logic)
    if (a >= 0xE0000000) return;                              // core registers (SysTick, NVIC, SCB): ignored
    this.bad(a, 'writes to');
  }
  w16(a, v) {
    a >>>= 0;
    if (a >= RAM_BASE && a < RAM_BASE + RAM_SIZE - 1) { this.rv.setUint16(a - RAM_BASE, v, true); return; }
    if ((a >= 0x40000000 && a < 0x60000000) || a >= 0xE0000000) return;
    this.bad(a, 'writes to');
  }
  w32(a, v) {
    a >>>= 0;
    if (a >= RAM_BASE && a < RAM_BASE + RAM_SIZE - 3) { this.rv.setUint32(a - RAM_BASE, v >>> 0, true); return; }
    if ((a >= 0x40000000 && a < 0x60000000) || a >= 0xE0000000) return;
    this.bad(a, 'writes to');
  }
  reg(n) { return n === 15 ? (this.pc + 4) >>> 0 : this.r[n]; }

  // ---- flags ----
  nz(v) { this.N = v >>> 31; this.Z = v === 0 ? 1 : 0; }
  add(a, b, c) {           // a + b + c, sets NZCV
    const s = a + b + c, res = s >>> 0;
    this.C = s > 0xFFFFFFFF ? 1 : 0;
    this.V = (((a ^ res) & (b ^ res)) >>> 31);
    this.nz(res); return res;
  }
  sub(a, b, c) {           // a - b - (1 - c)  (c = 1: plain subtract)
    const nb = (~b) >>> 0;
    return this.add(a, nb, c);
  }
  cond(c) {
    switch (c) {
      case 0: return this.Z === 1; case 1: return this.Z === 0;
      case 2: return this.C === 1; case 3: return this.C === 0;
      case 4: return this.N === 1; case 5: return this.N === 0;
      case 6: return this.V === 1; case 7: return this.V === 0;
      case 8: return this.C === 1 && this.Z === 0; case 9: return this.C === 0 || this.Z === 1;
      case 10: return this.N === this.V; case 11: return this.N !== this.V;
      case 12: return this.Z === 0 && this.N === this.V; case 13: return this.Z === 1 || this.N !== this.V;
      default: return true;
    }
  }

  // ---- run until a hook says stop, EXIT_ADDR is reached or the budget is used ----
  run(budget) {
    const r = this.r, hookIdx = this.hookIdx, hooks = this.hooks;
    let n = 0;
    while (n < budget) {
      const pc = this.pc;
      if (pc === (EXIT_ADDR & ~1)) return 'exit';
      const fo = pc - FLASH_BASE;
      if (fo >= 0 && fo < FLASH_SIZE) {
        const h = hookIdx[fo >> 1];
        if (h) { const res = hooks[h - 1](this); if (res) { this.count += n; return res; } continue; }
      } else this.bad(pc, 'runs code at');
      const op = this.fv.getUint16(fo, true);
      n++;
      this.pc = pc + 2;
      switch (op >>> 11) {
        case 0: { // LSL imm
          const m = r[(op >> 3) & 7], i = (op >> 6) & 31, d = op & 7;
          if (i === 0) { r[d] = m; this.nz(m); }
          else { this.C = (m >>> (32 - i)) & 1; const v = (m << i) >>> 0; r[d] = v; this.nz(v); }
          break;
        }
        case 1: { // LSR imm
          const m = r[(op >> 3) & 7], i = (op >> 6) & 31, d = op & 7;
          if (i === 0) { this.C = m >>> 31; r[d] = 0; this.nz(0); }
          else { this.C = (m >>> (i - 1)) & 1; const v = m >>> i; r[d] = v; this.nz(v); }
          break;
        }
        case 2: { // ASR imm
          const m = r[(op >> 3) & 7], i = (op >> 6) & 31, d = op & 7;
          if (i === 0) { this.C = m >>> 31; const v = ((m | 0) >> 31) >>> 0; r[d] = v; this.nz(v); }
          else { this.C = ((m | 0) >> (i - 1)) & 1; const v = ((m | 0) >> i) >>> 0; r[d] = v; this.nz(v); }
          break;
        }
        case 3: { // ADD/SUB reg / imm3
          const a = r[(op >> 3) & 7], x = (op >> 6) & 7, b = (op & 0x400) ? x : r[x], d = op & 7;
          r[d] = (op & 0x200) ? this.sub(a, b, 1) : this.add(a, b, 0);
          break;
        }
        case 4: { const d = (op >> 8) & 7, v = op & 0xFF; r[d] = v; this.nz(v); break; }            // MOV imm
        case 5: { this.sub(r[(op >> 8) & 7], op & 0xFF, 1); break; }                                    // CMP imm
        case 6: { const d = (op >> 8) & 7; r[d] = this.add(r[d], op & 0xFF, 0); break; }                // ADD imm8
        case 7: { const d = (op >> 8) & 7; r[d] = this.sub(r[d], op & 0xFF, 1); break; }                // SUB imm8
        case 8: {
          if (!(op & 0x400)) {               // data processing
            const d = op & 7, a = r[d], b = r[(op >> 3) & 7];
            switch ((op >> 6) & 15) {
              case 0: { const v = (a & b) >>> 0; r[d] = v; this.nz(v); break; }
              case 1: { const v = (a ^ b) >>> 0; r[d] = v; this.nz(v); break; }
              case 2: { const s = b & 0xFF; let v = a;
                if (s > 0) { if (s < 32) { this.C = (a >>> (32 - s)) & 1; v = (a << s) >>> 0; } else { this.C = s === 32 ? a & 1 : 0; v = 0; } }
                r[d] = v; this.nz(v); break; }
              case 3: { const s = b & 0xFF; let v = a;
                if (s > 0) { if (s < 32) { this.C = (a >>> (s - 1)) & 1; v = a >>> s; } else { this.C = s === 32 ? a >>> 31 : 0; v = 0; } }
                r[d] = v; this.nz(v); break; }
              case 4: { const s = b & 0xFF; let v = a;
                if (s > 0) { if (s < 32) { this.C = ((a | 0) >> (s - 1)) & 1; v = ((a | 0) >> s) >>> 0; } else { this.C = a >>> 31; v = ((a | 0) >> 31) >>> 0; } }
                r[d] = v; this.nz(v); break; }
              case 5: r[d] = this.add(a, b, this.C); break;
              case 6: r[d] = this.sub(a, b, this.C); break;
              case 7: { const s = b & 0xFF; let v = a;
                if (s > 0) { const m = s & 31; if (m) v = ((a >>> m) | (a << (32 - m))) >>> 0; this.C = v >>> 31; }
                r[d] = v; this.nz(v); break; }
              case 8: this.nz((a & b) >>> 0); break;
              case 9: r[d] = this.sub(0, b, 1); break;              // RSB #0 (NEG)
              case 10: this.sub(a, b, 1); break;
              case 11: this.add(a, b, 0); break;
              case 12: { const v = (a | b) >>> 0; r[d] = v; this.nz(v); break; }
              case 13: { const v = Math.imul(a, b) >>> 0; r[d] = v; this.nz(v); break; }
              case 14: { const v = (a & ~b) >>> 0; r[d] = v; this.nz(v); break; }
              case 15: { const v = (~b) >>> 0; r[d] = v; this.nz(v); break; }
            }
          } else {                             // hi-register ops, BX, BLX
            const d = (op & 7) | ((op >> 4) & 8), m = (op >> 3) & 15;
            switch ((op >> 8) & 3) {
              case 0: { const v = (this.reg(d) + this.reg(m)) >>> 0; if (d === 15) this.pc = v & ~1; else r[d] = v; break; }
              case 1: this.sub(this.reg(d), this.reg(m), 1); break;
              case 2: { const v = this.reg(m); if (d === 15) this.pc = v & ~1; else r[d] = v; break; }
              case 3: { const t = this.reg(m); if (op & 0x80) r[14] = (pc + 2) | 1; this.pc = t & ~1; break; }
            }
          }
          break;
        }
        case 9: { const d = (op >> 8) & 7; r[d] = this.r32(((pc + 4) & ~3) + (op & 0xFF) * 4); break; }  // LDR literal
        case 10: case 11: {                    // load/store register offset
          const t = op & 7, ad = (r[(op >> 3) & 7] + r[(op >> 6) & 7]) >>> 0;
          switch ((op >> 9) & 7) {
            case 0: this.w32(ad, r[t]); break;
            case 1: this.w16(ad, r[t] & 0xFFFF); break;
            case 2: this.w8(ad, r[t] & 0xFF); break;
            case 3: r[t] = ((this.r8(ad) << 24) >> 24) >>> 0; break;
            case 4: r[t] = this.r32(ad); break;
            case 5: r[t] = this.r16(ad); break;
            case 6: r[t] = this.r8(ad); break;
            case 7: r[t] = ((this.r16(ad) << 16) >> 16) >>> 0; break;
          }
          break;
        }
        case 12: { const t = op & 7; this.w32((r[(op >> 3) & 7] + ((op >> 6) & 31) * 4) >>> 0, r[t]); break; }
        case 13: { const t = op & 7; r[t] = this.r32((r[(op >> 3) & 7] + ((op >> 6) & 31) * 4) >>> 0); break; }
        case 14: { const t = op & 7; this.w8((r[(op >> 3) & 7] + ((op >> 6) & 31)) >>> 0, r[t] & 0xFF); break; }
        case 15: { const t = op & 7; r[t] = this.r8((r[(op >> 3) & 7] + ((op >> 6) & 31)) >>> 0); break; }
        case 16: { const t = op & 7; this.w16((r[(op >> 3) & 7] + ((op >> 6) & 31) * 2) >>> 0, r[t] & 0xFFFF); break; }
        case 17: { const t = op & 7; r[t] = this.r16((r[(op >> 3) & 7] + ((op >> 6) & 31) * 2) >>> 0); break; }
        case 18: { this.w32((r[13] + (op & 0xFF) * 4) >>> 0, r[(op >> 8) & 7]); break; }
        case 19: { r[(op >> 8) & 7] = this.r32((r[13] + (op & 0xFF) * 4) >>> 0); break; }
        case 20: { r[(op >> 8) & 7] = (((pc + 4) & ~3) + (op & 0xFF) * 4) >>> 0; break; }                // ADR
        case 21: { r[(op >> 8) & 7] = (r[13] + (op & 0xFF) * 4) >>> 0; break; }                         // ADD rd, SP, imm
        case 22: case 23: {                    // misc
          const o = (op >> 8) & 15;
          if (o === 0) { const v = (op & 0x7F) * 4; r[13] = (op & 0x80) ? (r[13] - v) >>> 0 : (r[13] + v) >>> 0; }
          else if (o === 2) {
            const m = r[(op >> 3) & 7], d = op & 7;
            switch ((op >> 6) & 3) {
              case 0: r[d] = ((m << 16) >> 16) >>> 0; break;
              case 1: r[d] = ((m << 24) >> 24) >>> 0; break;
              case 2: r[d] = m & 0xFFFF; break;
              case 3: r[d] = m & 0xFF; break;
            }
          } else if (o === 4 || o === 5) {   // PUSH
            let sp = r[13];
            if (op & 0x100) { sp -= 4; }
            for (let i = 0; i < 8; i++) if (op & (1 << i)) sp -= 4;
            sp >>>= 0; r[13] = sp;
            let a = sp;
            for (let i = 0; i < 8; i++) if (op & (1 << i)) { this.w32(a, r[i]); a += 4; }
            if (op & 0x100) this.w32(a, r[14]);
          } else if (o === 12 || o === 13) { // POP
            let a = r[13];
            for (let i = 0; i < 8; i++) if (op & (1 << i)) { r[i] = this.r32(a); a += 4; }
            if (op & 0x100) { this.pc = this.r32(a) & ~1; a += 4; }
            r[13] = a >>> 0;
          } else if (o === 6) { /* CPS: interrupts are not emulated */ }
          else if (o === 10) {
            const m = r[(op >> 3) & 7], d = op & 7, k = (op >> 6) & 3;
            if (k === 0) r[d] = (((m & 0xFF) << 24) | ((m & 0xFF00) << 8) | ((m >>> 8) & 0xFF00) | (m >>> 24)) >>> 0;
            else if (k === 1) r[d] = (((m & 0x00FF00FF) << 8) | ((m >>> 8) & 0x00FF00FF)) >>> 0;
            else if (k === 3) r[d] = ((((m & 0xFF) << 24) >> 16) | ((m >>> 8) & 0xFF)) >>> 0;
            else throw new Stop(`unknown instruction 0x${op.toString(16)} at 0x${pc.toString(16)}`);
          } else if (o === 14) throw new Stop(`firmware stopped at a breakpoint (BKPT) at 0x${pc.toString(16)}`);
          else if (o === 15) { /* NOP, YIELD, WFE, WFI, SEV */ }
          else throw new Stop(`unknown instruction 0x${op.toString(16)} at 0x${pc.toString(16)}`);
          break;
        }
        case 24: {                             // STMIA rn!
          const b = (op >> 8) & 7; let a = r[b];
          for (let i = 0; i < 8; i++) if (op & (1 << i)) { this.w32(a, r[i]); a += 4; }
          r[b] = a >>> 0; break;
        }
        case 25: {                             // LDMIA rn(!)
          const b = (op >> 8) & 7; let a = r[b];
          for (let i = 0; i < 8; i++) if (op & (1 << i)) { r[i] = this.r32(a); a += 4; }
          if (!(op & (1 << b))) r[b] = a >>> 0;
          break;
        }
        case 26: case 27: {                    // B<cond>, UDF, SVC
          const c = (op >> 8) & 15;
          if (c === 15) throw new Stop(`firmware calls the RTOS kernel directly (SVC) at 0x${pc.toString(16)}`);
          if (c === 14) throw new Stop(`firmware hit an undefined instruction (UDF) at 0x${pc.toString(16)}`);
          if (this.cond(c)) this.pc = (pc + 4 + (((op & 0xFF) << 24) >> 23)) >>> 0;
          break;
        }
        case 28: { this.pc = (pc + 4 + (((op & 0x7FF) << 21) >> 20)) >>> 0; break; }                    // B
        case 30: {                             // 32-bit: BL, MRS, MSR, barriers
          const h2 = this.fv.getUint16(fo + 2, true);
          this.pc = pc + 4;
          if ((h2 & 0xD000) === 0xD000) {
            const S = (op >> 10) & 1, J1 = (h2 >> 13) & 1, J2 = (h2 >> 11) & 1;
            const I1 = (~(J1 ^ S)) & 1, I2 = (~(J2 ^ S)) & 1;
            let off = (S << 24) | (I1 << 23) | (I2 << 22) | ((op & 0x3FF) << 12) | ((h2 & 0x7FF) << 1);
            off = (off << 7) >> 7;
            r[14] = (pc + 4) | 1;
            this.pc = (pc + 4 + off) >>> 0;
          } else if (op === 0xF3EF && (h2 & 0xF000) === 0x8000) {     // MRS
            const sysm = h2 & 0xFF; r[(h2 >> 8) & 15] = (sysm === 8 || sysm === 9) ? r[13] : 0;
          } else if ((op & 0xFFF0) === 0xF380 && (h2 & 0xFF00) === 0x8800) { /* MSR: ignored */ }
          else if (op === 0xF3BF && (h2 & 0xFF00) === 0x8F00) { /* DSB, DMB, ISB */ }
          else throw new Stop(`unknown 32-bit instruction 0x${op.toString(16)} ${h2.toString(16)} at 0x${pc.toString(16)}`);
          break;
        }
        default: throw new Stop(`unknown instruction 0x${op.toString(16)} at 0x${pc.toString(16)}`);
      }
    }
    this.count += n;
    return 'budget';
  }
}

// ------------------------------------------------------------- loading --------------------------------------------------------------
// The exact .bin that is on the board + the symbols of the .elf that made it.
export function loadFirmware(bin, base, syms) {
  const need = ['_sidata', '_sdata', '_edata', '_sbss', '_ebss'];
  for (const n of need) if (!syms[n]) throw new Stop(`symbol ${n} missing (linker file)`);
  return { bin, base, syms };
}
function freshCpu(fw) {
  const cpu = new Cpu();
  cpu.flash.set(fw.bin, fw.base - FLASH_BASE);
  const s = fw.syms, sid = s._sidata[0], sd = s._sdata[0], ed = s._edata[0], sb = s._sbss[0], eb = s._ebss[0];
  cpu.ram.set(cpu.flash.subarray(sid - FLASH_BASE, sid - FLASH_BASE + (ed - sd)), sd - RAM_BASE);   // .data from flash
  cpu.ram.fill(0, sb - RAM_BASE, eb - RAM_BASE);                                                     // .bss
  return cpu;
}

// ------------------------------------------------------------ main board ------------------------------------------------------------
export const MAIN_REQUIRED = ['StartMainTask', 'StartTaskSlave', 'ModbusDATA', 'current_power_state', 'relay_status',
  'current_scenario_display', 'current_issue_display', 'system_ready', 'osDelay', 'GetTemp', 'GetDigInp', 'GetDCVoltage', 'RemoteCmd_OnMessage'];
const RTOS_OK = ['osMutexAcquire', 'osMutexRelease', 'osSemaphoreAcquire', 'osSemaphoreRelease', 'xQueueSemaphoreTake', 'xQueueGenericSend',
  'xQueueGiveFromISR', 'vPortEnterCritical', 'vPortExitCritical', 'osKernelLock', 'osKernelUnlock', 'vTaskSuspendAll', 'xTaskResumeAll'];
const NO_HW = ['Setpoints_InitAndLoad', 'Setpoints_SaveToFile', 'RemoteCmd_LoadConfig', 'start_module', 'EvLog', 'EvLog_Flush',
  'printf', 'puts', 'putchar', '_write', 'push_ack', 'SPI_LED_Init'];
export const SCEN_NAME = { 0: 'Standby', 1: 'Charging', 2: 'Cooling', 3: 'D-cooling', 4: 'Defrost', 5: 'Manual', [-1]: 'Fault stop' };

// inputs: { T: [5 values or {from,to,over_s,start_s}], DI: [5], DC: [2], P: [3], on: 1, sp: null | [21 values],
//           cmds: [{ at_s, json }], cmd_key }
// opts:   { seconds, onProgress(fraction) }
export function predictMain(fw, inputs, opts = {}) {
  const syms = fw.syms, miss = MAIN_REQUIRED.filter((n) => !syms[n]);
  if (miss.length) return { ok: false, reason: 'missing symbol ' + miss.join(', ') };
  const END = Math.round((opts.seconds ?? 600) * 1000);
  const cpu = freshCpu(fw), r = cpu.r;
  let clock = 0;
  const val = (x, t) => (x && typeof x === 'object') ? (t <= (x.start_s ?? 0) ? x.from : t >= (x.start_s ?? 0) + x.over_s ? x.to : x.from + (x.to - x.from) * (t - (x.start_s ?? 0)) / x.over_s) : Number(x);
  const inp = (arr, i) => val(arr[i - 1], clock / 1000);
  const ret = (c, v) => { if (v !== undefined) c.r[0] = v >>> 0; c.pc = c.r[14] & ~1; return null; };
  const addr = (n) => syms[n][0];
  const mb = addr('ModbusDATA'), mbN = Math.max(1, (syms.ModbusDATA[1] || 96) >> 1);
  const setReg = (i, v) => { if (i < mbN) cpu.w16(mb + 2 * i, v & 0xFFFF); };

  // fakes at the hardware edge
  const hk = (n, f) => { if (syms[n]) cpu.hook(addr(n), f); };
  hk('GetTemp', (c) => ret(c, f2u(inp(inputs.T, c.r[0] & 0xFF))));
  hk('GetDigInp', (c) => ret(c, inp(inputs.DI, c.r[0] & 0xFF) ? 1 : 0));
  hk('GetDCVoltage', (c) => ret(c, f2u(inp(inputs.DC, c.r[0] & 0xFF))));
  hk('GetPressureBar', (c) => { const p = inputs.P || []; if (c.r[1]) c.w8(c.r[1], 0); return ret(c, f2u(p.length ? inp(p, c.r[0] & 0xFF) : 10)); });
  for (const n of ['osKernelGetTickCount', 'xTaskGetTickCount', 'HAL_GetTick', 'osKernelGetSysTimerCount']) hk(n, (c) => ret(c, clock));
  // opts.refCheck: only for checking this interpreter against the Unicorn reference (same fakes as that script)
  for (const n of opts.refCheck ? opts.refCheck : NO_HW) hk(n, (c) => ret(c, 0));
  if (opts.refCheck) cpu.hwZero = true;
  for (const n of RTOS_OK) hk(n, (c) => ret(c, n.startsWith('x') ? 1 : 0));    // FreeRTOS x...: pdTRUE; CMSIS os...: osOK

  // tasks (cooperative: a task runs until it calls osDelay)
  const STK = RAM_BASE + RAM_SIZE;
  const tasks = (opts.tasks || ['StartMainTask', 'StartTaskSlave']).map((n, i) => [n, STK - i * 0x4000]).map(([n, sp]) => ({ name: n, wake: 0,
    regs: (() => { const a = new Uint32Array(16); a[13] = sp; a[14] = EXIT_ADDR | 1; return a; })(), pc: addr(n) & ~1, N: 0, Z: 0, C: 0, V: 0, ran: 0 }));
  let cur = null;
  const save = (t) => { t.regs.set(r); t.pc = cpu.pc; t.N = cpu.N; t.Z = cpu.Z; t.C = cpu.C; t.V = cpu.V; };
  const load = (t) => { r.set(t.regs); cpu.pc = t.pc; cpu.N = t.N; cpu.Z = t.Z; cpu.C = t.C; cpu.V = t.V; };
  const delay = (ms) => {
    cur.wake = clock + Math.max(1, ms >>> 0);
    r[0] = 0; cpu.pc = r[14] & ~1;
    return 'yield';
  };
  hk('osDelay', (c) => delay(c.r[0]));
  hk('vTaskDelay', (c) => delay(c.r[0]));
  hk('osDelayUntil', (c) => delay(Math.max(0, (c.r[0] >>> 0) - clock)));

  // outputs
  const rows = [];
  let last = '';
  const rd16 = (n) => cpu.r16(addr(n)), rd8 = (n) => cpu.r8(addr(n));
  const snap = () => {
    const sc = (rd8('current_scenario_display') << 24) >> 24, rel = rd16('relay_status'), iss = rd8('current_issue_display');
    const key = sc + '|' + rel + '|' + iss;
    if (key !== last) {
      last = key;
      const hold = mbN > 45 ? cpu.r16(mb + 90) : null;
      rows.push({ t: clock / 1000, scenario: sc, mode: SCEN_NAME[sc] ?? String(sc), relays: rel, issue: iss, hold_s: hold });
    }
  };

  // the UI board's side of the DB9 link (no UI firmware): power and button every 100 ms, setpoints once if given
  const ui = () => {
    if (opts.refCheck) return;
    setReg(0, inputs.on === 0 ? 0 : 1);
    setReg(22, inputs.on === 0 ? 0 : 1);
  };
  let spDone = !inputs.sp;
  const cmds = (inputs.cmds || []).slice().sort((a, b) => a.at_s - b.at_s);
  const scratch = RAM_BASE + RAM_SIZE - 0x9000;          // RAM above the real 36 KB, used to pass strings in
  const callFn = (fnAddr, args) => {                     // run one firmware function to its end (used for remote commands)
    const keep = { regs: new Uint32Array(r), pc: cpu.pc, N: cpu.N, Z: cpu.Z, C: cpu.C, V: cpu.V };
    r.fill(0); args.forEach((a, i) => { r[i] = a >>> 0; }); r[13] = STK - 0x8000; r[14] = EXIT_ADDR | 1; cpu.pc = fnAddr & ~1;
    const res = cpu.run(5e6);
    const out = r[0];
    load({ regs: keep.regs, ...keep });
    if (res !== 'exit') throw new Stop('a remote command did not finish (' + res + ')');
    return out;
  };

  cpu.w8(addr('current_power_state'), inputs.on === 0 ? 0 : 1);
  if (syms.new_button_status) cpu.w16(addr('new_button_status'), inputs.on === 0 ? 0 : 1);
  ui();
  let nextUi = 100, lastP = 0;
  const t0 = Date.now();
  try {
    for (;;) {
      // pick the task that wakes first
      let t = tasks[0];
      for (const x of tasks) if (x.wake < t.wake) t = x;
      if (t.wake > clock) clock = t.wake;
      if (clock >= END) break;
      while (nextUi <= clock) {
        ui();
        if (!spDone && rd8('system_ready')) {
          inputs.sp.forEach((v, i) => setReg(i + 1, Math.round(Number(v) * 10)));   // Modbus_SendScaledFloat: value x SCALE_FACTOR (10), int16
          spDone = true;
        }
        nextUi += 100;
      }
      while (cmds.length && cmds[0].at_s * 1000 <= clock) {
        const c = cmds.shift();
        const txt = JSON.stringify({ ...c.json, k: inputs.cmd_key, id: 900000 + rows.length }) + '\0';
        for (let i = 0; i < txt.length; i++) cpu.ram[scratch - RAM_BASE + i] = txt.charCodeAt(i);
        callFn(addr('RemoteCmd_OnMessage'), [scratch]);
      }
      cur = t; load(t);
      const res = cpu.run(5e6);
      if (res === 'budget') throw new Stop(`task ${t.name} never waits (ran 5 million instructions without osDelay)`);
      if (res === 'exit') throw new Stop(`task ${t.name} ended`);
      save(t);
      snap();
      if (opts.onProgress && clock - lastP >= 10000) { lastP = clock; opts.onProgress(clock / END); }
    }
  } catch (e) {
    if (e.stop) return { ok: false, reason: e.message, rows, t: clock / 1000, instructions: cpu.count };
    throw e;
  }
  const regs = []; for (let i = 0; i < mbN; i++) regs.push((cpu.r16(mb + 2 * i) << 16) >> 16);
  return { ok: true, rows, regs, instructions: cpu.count, ms: Date.now() - t0, end_s: END / 1000 };
}

// ------------------------------------------------------------- ELF -------------------------------------------------------------------
// Upload time only: .elf -> { bin, base, syms }. The .bin is made exactly as the dashboard always did (PT_LOAD with file data,
// placed at its flash address, gaps 0xFF), so its CRC32 is the one the board reports.
export function parseElf(buf) {
  const b = new Uint8Array(buf), v = new DataView(b.buffer, b.byteOffset, b.byteLength);
  if (b[0] !== 0x7f || b[1] !== 0x45 || b[2] !== 0x4c || b[3] !== 0x46) throw new Error('Not an ELF file.');
  if (b[4] !== 1 || b[5] !== 1) throw new Error('ELF must be 32-bit little-endian (STM32).');
  if (v.getUint16(18, true) !== 40) throw new Error('ELF is not for ARM.');
  const shoff = v.getUint32(32, true), shsz = v.getUint16(46, true), shn = v.getUint16(48, true);
  const secs = [];
  for (let i = 0; i < shn; i++) {
    const o = shoff + i * shsz;
    secs.push({ type: v.getUint32(o + 4, true), off: v.getUint32(o + 16, true), size: v.getUint32(o + 20, true), link: v.getUint32(o + 24, true), entsize: v.getUint32(o + 36, true) });
  }
  const st = secs.find((s) => s.type === 2);              // SHT_SYMTAB
  const syms = {};
  if (st) {
    const str = secs[st.link], dec = new TextDecoder('latin1');
    for (let o = st.off; o + 16 <= st.off + st.size; o += 16) {
      const nm = v.getUint32(o, true), value = v.getUint32(o + 4, true), size = v.getUint32(o + 8, true), info = b[o + 12], shndx = v.getUint16(o + 14, true);
      const type = info & 15, bind = info >> 4;
      if (!nm || type === 3 || type === 4) continue;      // section / file symbols
      let e = str.off + nm; while (b[e]) e++;
      const name = dec.decode(b.subarray(str.off + nm, e));
      if (!name || name.startsWith('$')) continue;
      const t = type === 2 ? 'F' : type === 1 ? 'O' : 'N';
      if (t === 'N' && !(bind === 1 && shndx)) continue;  // keep global linker symbols such as _sidata
      if (!syms[name] || bind === 1) syms[name] = [value, size, t];
    }
  }
  return { syms, hasSymtab: !!st };
}
