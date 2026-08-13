// SPDX-License-Identifier: MulanPSL-2.0
// Copyright (c) 2025-2026 RedRISC Technology Co. Ltd.

package xs.infra.axi

import chisel3._
import chisel3.util._

class DecErrHandler(params: AxiParams) extends Module {
  val io = IO(new Bundle {
    val aw = Flipped(Decoupled(new AWFlit(params)))
    val w = Flipped(Decoupled(new WFlit(params)))
    val b = Decoupled(new BFlit(params))
  })

  private val sIdle :: sDrain :: sResp :: Nil = Enum(3)
  private val state = RegInit(sIdle)
  private val savedId = Reg(UInt(params.idBits.W))

  io.aw.ready := false.B
  io.w.ready := false.B
  io.b.valid := false.B
  io.b.bits.id := savedId
  io.b.bits.resp := 3.U
  io.b.bits.user := 0.U

  switch(state) {
    is(sIdle) {
      io.aw.ready := true.B
      when(io.aw.fire) {
        savedId := io.aw.bits.id
        state := sDrain
      }
    }
    is(sDrain) {
      io.w.ready := true.B
      when(io.w.fire && io.w.bits._last) {
        state := sResp
      }
    }
    is(sResp) {
      io.b.valid := true.B
      when(io.b.fire) {
        state := sIdle
      }
    }
  }
}
