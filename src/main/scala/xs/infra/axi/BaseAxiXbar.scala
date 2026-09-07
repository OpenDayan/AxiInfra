// SPDX-License-Identifier: MulanPSL-2.0
// Copyright (c) 2025-2026 RedRISC Technology Co. Ltd.

package xs.infra.axi

import chisel3._
import chisel3.util._

/** Conventional auto-tagged XBar wrapper; an explicit ID plan also supports
  * multilevel fabrics without adding a source tag at every hop.
  */
class BaseAxiXbar(
  mstParams: Seq[AxiParams],
  slvMatchers: Seq[AXFlit => Bool],
  connectivity: Seq[Seq[Boolean]] = Seq.empty,
  defaultSlave: Option[Int] = None,
  targetGroups: Seq[Seq[Int]] = Seq.empty,
  idRouting: Option[AxiIdRouting] = None,
  axSelect: (AXFlit, AXFlit) => Bool = (self, other) => self.qos.andR || !other.qos.andR
) extends Module {
  require(mstParams.nonEmpty && slvMatchers.nonEmpty)
  private val mstSize = mstParams.size
  private val slvSize = slvMatchers.size
  private val ids = idRouting.getOrElse {
    val localBits = mstParams.map(_.idBits).max
    AxiIdRouting.tagged(localBits + log2Ceil(mstSize),
      mstParams.indices.map(i => AxiIdRange(BigInt(i) << localBits, localBits)))
  }
  private val sourceParams = mstParams.map(_.copy(idBits = ids.idBits))
  private val targetParams = AxiSlvParamsCalc(mstParams).copy(idBits = ids.idBits)
  private val routes = if (connectivity.isEmpty) Seq.fill(mstSize, slvSize)(true) else connectivity
  require(routes.size == mstSize && routes.forall(_.size == slvSize))
  require(mstParams.forall(_.dataBits == targetParams.dataBits))

  val io = IO(new Bundle {
    val upstream = MixedVec(mstParams.map(p => Flipped(new AxiBundle(p))))
    val downstream = MixedVec(Seq.fill(slvSize)(new AxiBundle(targetParams)))
  })

  private val tagger = Module(new BaseAxiTagger(mstParams, ids.idBits, ids.tags))
  private val router = Module(new BaseAxiRouter(
    mstParams = sourceParams,
    slvParams = Seq.fill(slvSize)(targetParams),
    scheduleGen = Vec(mstSize, UInt(slvSize.W)),
    forward = (master: Int, _: AXFlit, selected: Vec[UInt]) => selected(master),
    reverse = ids.reverse,
    connectivity = routes,
    axSelect = axSelect
  ))
  private val awScheduler = Module(new AxiRouteScheduler(
    requestTypes = sourceParams.map(new AWFlit(_)),
    slvMatchers = slvMatchers,
    connectivity = routes,
    defaultSlave = defaultSlave,
    targetGroups = targetGroups
  ))
  private val arScheduler = Module(new AxiRouteScheduler(
    requestTypes = sourceParams.map(new ARFlit(_)),
    slvMatchers = slvMatchers,
    connectivity = routes,
    defaultSlave = defaultSlave,
    targetGroups = targetGroups
  ))

  tagger.io.upstream <> io.upstream
  router.io.upstream <> tagger.io.downstream
  io.downstream <> router.io.downstream
  for (master <- mstParams.indices) {
    awScheduler.io.requests(master).valid := router.io.upstream(master).aw.valid
    awScheduler.io.requests(master).bits := router.io.upstream(master).aw.bits
    awScheduler.io.requestReady(master) := router.io.upstream(master).aw.ready
    arScheduler.io.requests(master).valid := router.io.upstream(master).ar.valid
    arScheduler.io.requests(master).bits := router.io.upstream(master).ar.bits
    arScheduler.io.requestReady(master) := router.io.upstream(master).ar.ready
  }
  awScheduler.io.admit := router.io.awAdmit
  arScheduler.io.admit := VecInit(Seq.fill(mstSize)(true.B))
  router.io.awSchedule := awScheduler.io.selected
  router.io.arSchedule := arScheduler.io.selected
}
