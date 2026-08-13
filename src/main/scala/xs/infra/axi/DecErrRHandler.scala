// SPDX-License-Identifier: MulanPSL-2.0
// Copyright (c) 2025-2026 RedRISC Technology Co. Ltd.

package xs.infra.axi

import chisel3._
import chisel3.util._

class DecErrRHandler(params: AxiParams) extends Module {
  val io = IO(new Bundle {
    val ar = Flipped(Decoupled(new ARFlit(params)))
    val r = Decoupled(new RFlit(params))
  })

  private val sIdle :: sResp :: Nil = Enum(2)
  private val state = RegInit(sIdle)
  private val savedId = Reg(UInt(params.idBits.W))
  private val remaining = Reg(UInt(params.lenBits.W))

  io.ar.ready := false.B
  io.r.valid := false.B
  io.r.bits.id := savedId
  io.r.bits.data := 0.U
  io.r.bits.resp := 3.U
  io.r.bits.last := (remaining === 0.U).asUInt
  io.r.bits.user := 0.U

  switch(state) {
    is(sIdle) {
      io.ar.ready := true.B
      when(io.ar.fire) {
        savedId := io.ar.bits.id
        remaining := io.ar.bits.len
        state := sResp
      }
    }
    is(sResp) {
      io.r.valid := true.B
      when(io.r.fire) {
        when(remaining === 0.U) {
          state := sIdle
        }.otherwise {
          remaining := remaining - 1.U
        }
      }
    }
  }
}
