/* 
 * CTCP vs TCP Reno vs TCP Veno Comparison
 * NS-3.45 Test Script
 *
 * Topology: Dumbbell
 *
 *   Sender0 ─┐                    ┌─ Receiver0
 *   Sender1 ─┤─ R1 ──[bottleneck]── R2 ─┤─ Receiver1
 *   Sender2 ─┘                    └─ Receiver2
 *
 * Metrics collected:
 *   - Throughput (Mbps) via FlowMonitor
 *   - End-to-end delay (ms) via FlowMonitor
 *   - Packet drop ratio via FlowMonitor
 *   - Cwnd trace (per-flow .cwnd files)
 *   - Queue occupancy trace (queue-occupancy.dat)
 *
 * Build:
 *   Copy this file into scratch/ and run:
 *   ./ns3 run "ctcp-comparison --variant=Reno"
 *   ./ns3 run "ctcp-comparison --variant=Veno"
 *   ./ns3 run "ctcp-comparison --variant=Compound"
 *
 *   Or run all three sequentially in a shell script (see below).
 *
 * Output files (written to current directory):
 *   flow-stats-<variant>.txt    – per-flow FlowMonitor summary
 *   summary-<variant>.csv       – single-line CSV for plotting
 *   cwnd-<variant>-flowN.dat    – cwnd vs time for each sender
 *   queue-<variant>.dat         – bottleneck queue length vs time
 */

 #include "ns3/applications-module.h"
 #include "ns3/core-module.h"
 #include "ns3/flow-monitor-module.h"
 #include "ns3/internet-module.h"
 #include "ns3/network-module.h"
 #include "ns3/point-to-point-module.h"
 #include "ns3/traffic-control-module.h"
 
 #include <fstream>
 #include <iomanip>
 #include <sstream>
 #include <vector>
 
 using namespace ns3;
 
 NS_LOG_COMPONENT_DEFINE("CtcpComparison");
 
 // ─────────────────────────────────────────────────────────────────────────────
 //  Global trace streams (one per sender)
 // ─────────────────────────────────────────────────────────────────────────────
 static std::vector<std::ofstream*> g_cwndStreams;
 static std::ofstream               g_queueStream;
 static std::string                 g_variant;
 
 // ─────────────────────────────────────────────────────────────────────────────
 //  Cwnd trace callback
 // ─────────────────────────────────────────────────────────────────────────────
 void
 CwndTracer(uint32_t flowIdx, uint32_t oldVal, uint32_t newVal)
 {
     if (flowIdx < g_cwndStreams.size() && g_cwndStreams[flowIdx]->is_open())
     {
         *g_cwndStreams[flowIdx] << Simulator::Now().GetSeconds() << "\t"
                                 << newVal / 1448.0 // convert bytes → MSS-approx
                                 << "\n";
     }
 }
 
 // ─────────────────────────────────────────────────────────────────────────────
 //  Queue occupancy trace callback
 // ─────────────────────────────────────────────────────────────────────────────
 void
 QueueTracer(uint32_t /*oldVal*/, uint32_t newVal)
 {
     if (g_queueStream.is_open())
     {
         g_queueStream << Simulator::Now().GetSeconds() << "\t" << newVal << "\n";
     }
 }
 
 // ─────────────────────────────────────────────────────────────────────────────
 //  Connect cwnd traces after apps start (sockets created at sim-time)
 // ─────────────────────────────────────────────────────────────────────────────
 void
 ConnectCwndTrace(Ptr<Node> sender, uint32_t flowIdx)
 {
     // BulkSendApplication stores the socket in "Socket" attribute
     Ptr<Application>     app    = sender->GetApplication(0);
     Ptr<BulkSendApplication> bsa = DynamicCast<BulkSendApplication>(app);
     if (!bsa)
         return;
 
     Ptr<Socket> sock = bsa->GetSocket();
     if (!sock)
     {
         // Socket might not be created yet – retry 10 ms later
         Simulator::Schedule(MilliSeconds(10), &ConnectCwndTrace, sender, flowIdx);
         return;
     }
 
     Ptr<TcpSocketBase> tcpSock = DynamicCast<TcpSocketBase>(sock);
     if (tcpSock)
     {
         tcpSock->TraceConnectWithoutContext(
             "CongestionWindow",
             MakeBoundCallback(&CwndTracer, flowIdx));
     }
 }
 
 // ─────────────────────────────────────────────────────────────────────────────
 //  Main
 // ─────────────────────────────────────────────────────────────────────────────
 int
 main(int argc, char* argv[])
 {
     // ── Simulation parameters ────────────────────────────────────────────────
     std::string variant       = "Compound";   // Reno | Veno | Compound
     uint32_t    numFlows      = 3;            // flows per experiment
     double      simTime       = 30.0;         // seconds
     std::string bottleneckBw  = "10Mbps";
     std::string bottleneckDly = "50ms";       // one-way → RTT ≈ 100 ms
     std::string accessBw      = "100Mbps";
     std::string accessDly     = "1ms";
     uint32_t    queueSize     = 100;          // packets (DropTail)
     uint32_t    maxBytes      = 0;            // 0 = unlimited
 
     CommandLine cmd;
     cmd.AddValue("variant",       "TCP variant: Reno, Veno, Compound", variant);
     cmd.AddValue("numFlows",      "Number of parallel flows",          numFlows);
     cmd.AddValue("simTime",       "Simulation duration (s)",           simTime);
     cmd.AddValue("bottleneckBw",  "Bottleneck link bandwidth",         bottleneckBw);
     cmd.AddValue("bottleneckDly", "Bottleneck link one-way delay",     bottleneckDly);
     cmd.AddValue("queueSize",     "DropTail queue size (packets)",     queueSize);
     cmd.Parse(argc, argv);
 
     g_variant = variant;
 
     // ── Select TCP congestion algorithm ──────────────────────────────────────
     if (variant == "Reno")
         Config::SetDefault("ns3::TcpL4Protocol::SocketType",
                            TypeIdValue(TcpLinuxReno::GetTypeId()));
     else if (variant == "Veno")
         Config::SetDefault("ns3::TcpL4Protocol::SocketType",
                            TypeIdValue(TcpVeno::GetTypeId()));
     else if (variant == "Compound")
         Config::SetDefault("ns3::TcpL4Protocol::SocketType",
                            TypeIdValue(TcpCompound::GetTypeId()));
     else
     {
         NS_FATAL_ERROR("Unknown variant: " << variant
                        << "  (choose Reno, Veno, or Compound)");
     }
 
     // Common TCP settings
     Config::SetDefault("ns3::TcpSocket::SegmentSize",         UintegerValue(1448));
     Config::SetDefault("ns3::TcpSocket::SndBufSize",          UintegerValue(4194304));
     Config::SetDefault("ns3::TcpSocket::RcvBufSize",          UintegerValue(4194304));
     Config::SetDefault("ns3::TcpSocket::InitialCwnd",         UintegerValue(10));
     Config::SetDefault("ns3::TcpL4Protocol::RecoveryType",
                        TypeIdValue(TcpPrrRecovery::GetTypeId()));
 
     // ── Build dumbbell topology ──────────────────────────────────────────────
     //   senders[0..N] ── router0 ──[bottleneck]── router1 ── receivers[0..N]
     NodeContainer senders, receivers, routers;
     senders.Create(numFlows);
     receivers.Create(numFlows);
     routers.Create(2);   // routers[0] = left, routers[1] = right
 
     PointToPointHelper p2pAccess, p2pBottleneck;
     p2pAccess.SetDeviceAttribute ("DataRate", StringValue(accessBw));
     p2pAccess.SetChannelAttribute("Delay",    StringValue(accessDly));
 
     p2pBottleneck.SetDeviceAttribute ("DataRate", StringValue(bottleneckBw));
     p2pBottleneck.SetChannelAttribute("Delay",    StringValue(bottleneckDly));
     // Disable built-in queue so TrafficControl takes over
    //  p2pBottleneck.SetQueue("ns3::DropTailQueue",
    //                         "MaxSize", StringValue("1p")); // minimal; TC manages it
 
     // Bottleneck link
     NetDeviceContainer bottleneckDevs = p2pBottleneck.Install(routers);
 
     // ── Install Internet stack ───────────────────────────────────────────────
     InternetStackHelper internet;
     internet.Install(senders);
     internet.Install(receivers);
     internet.Install(routers);
     
     // Traffic control – DropTail queue at bottleneck egress of router0
     TrafficControlHelper tch;
     tch.SetRootQueueDisc("ns3::FifoQueueDisc",
                          "MaxSize",
                          StringValue(std::to_string(queueSize) + "p"));
     QueueDiscContainer qdiscs = tch.Install(bottleneckDevs); // left router egress
 
     // Access links: senders → router0, router1 → receivers
     std::vector<NetDeviceContainer> senderDevs(numFlows), receiverDevs(numFlows);
     for (uint32_t i = 0; i < numFlows; i++)
     {
         senderDevs[i]   = p2pAccess.Install(senders.Get(i),   routers.Get(0));
         receiverDevs[i] = p2pAccess.Install(routers.Get(1),   receivers.Get(i));
     }
 
    //  // ── Install Internet stack ───────────────────────────────────────────────
    //  InternetStackHelper internet;
    //  internet.Install(senders);
    //  internet.Install(receivers);
    //  internet.Install(routers);
 
     // ── Assign IP addresses ──────────────────────────────────────────────────
     Ipv4AddressHelper ipv4;
 
     // Bottleneck: 10.1.0.0/30
     ipv4.SetBase("10.1.0.0", "255.255.255.252");
     ipv4.Assign(bottleneckDevs);
 
     // Access links: 10.2.i.0/30 and 10.3.i.0/30
     std::vector<Ipv4InterfaceContainer> receiverIfs(numFlows);
     for (uint32_t i = 0; i < numFlows; i++)
     {
         std::ostringstream sBase, rBase;
         sBase << "10.2." << i << ".0";
         rBase << "10.3." << i << ".0";
 
         ipv4.SetBase(sBase.str().c_str(), "255.255.255.252");
         ipv4.Assign(senderDevs[i]);
 
         ipv4.SetBase(rBase.str().c_str(), "255.255.255.252");
         receiverIfs[i] = ipv4.Assign(receiverDevs[i]);
     }
 
     Ipv4GlobalRoutingHelper::PopulateRoutingTables();
 
     // ── Applications: BulkSend (sender) + PacketSink (receiver) ─────────────
     uint16_t basePort = 9000;
 
     for (uint32_t i = 0; i < numFlows; i++)
     {
         Address sinkAddr(
             InetSocketAddress(receiverIfs[i].GetAddress(1), basePort + i));
 
         // Sink
         PacketSinkHelper sinkHelper("ns3::TcpSocketFactory", sinkAddr);
         ApplicationContainer sinkApp = sinkHelper.Install(receivers.Get(i));
         sinkApp.Start(Seconds(0.0));
         sinkApp.Stop(Seconds(simTime));
 
         // Sender – stagger starts slightly to avoid sync
         BulkSendHelper bulkHelper("ns3::TcpSocketFactory", sinkAddr);
         bulkHelper.SetAttribute("MaxBytes", UintegerValue(maxBytes));
         ApplicationContainer senderApp = bulkHelper.Install(senders.Get(i));
         senderApp.Start(Seconds(0.1 * (double)i));
         senderApp.Stop(Seconds(simTime));
     }
 
     // ── Open trace files ─────────────────────────────────────────────────────
     g_cwndStreams.resize(numFlows, nullptr);
     for (uint32_t i = 0; i < numFlows; i++)
     {
         std::string fname = "cwnd-" + variant + "-flow" + std::to_string(i) + ".dat";
         g_cwndStreams[i]  = new std::ofstream(fname);
         *g_cwndStreams[i] << "# Time(s)\tcwnd(MSS)\n";
     }
 
     g_queueStream.open("queue-" + variant + ".dat");
     g_queueStream << "# Time(s)\tQueueLen(pkts)\n";
 
     // ── Connect traces after apps start ──────────────────────────────────────
     for (uint32_t i = 0; i < numFlows; i++)
     {
         Simulator::Schedule(Seconds(0.15 + 0.1 * (double)i),
                             &ConnectCwndTrace,
                             senders.Get(i),
                             i);
     }
 
     // Queue occupancy trace on the bottleneck queue disc
     Ptr<QueueDisc> qdisc = qdiscs.Get(0);
     qdisc->TraceConnectWithoutContext("PacketsInQueue",
                                       MakeCallback(&QueueTracer));
 
     // ── Flow Monitor ─────────────────────────────────────────────────────────
     FlowMonitorHelper flowMonHelper;
     Ptr<FlowMonitor>  flowMon = flowMonHelper.InstallAll();
 
     // ── Run ──────────────────────────────────────────────────────────────────
     Simulator::Stop(Seconds(simTime + 1.0));
     Simulator::Run();
 
     // ── Collect and print FlowMonitor statistics ──────────────────────────────
     flowMon->CheckForLostPackets();
     Ptr<Ipv4FlowClassifier> classifier =
         DynamicCast<Ipv4FlowClassifier>(flowMonHelper.GetClassifier());
     FlowMonitor::FlowStatsContainer stats = flowMon->GetFlowStats();
 
     std::string   statFile = "flow-stats-" + variant + ".txt";
     std::ofstream statOut(statFile);
 
     double totalThroughput = 0.0;  // Mbps
     double totalDelay      = 0.0;  // ms (mean over flows)
     double totalDropRatio  = 0.0;
     uint32_t flowCount     = 0;
 
     statOut << std::left
             << std::setw(8)  << "FlowID"
             << std::setw(22) << "Src→Dst"
             << std::setw(14) << "Throughput"
             << std::setw(14) << "MeanDelay"
             << std::setw(14) << "DropRatio"
             << std::setw(12) << "TxPkts"
             << std::setw(12) << "RxPkts"
             << "\n";
     statOut << std::string(96, '-') << "\n";
 
     for (auto& kv : stats)
     {
         Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow(kv.first);
 
         // Skip reverse (ACK) flows – identify by destination port >= basePort
         if (t.destinationPort < basePort)
             continue;
 
         FlowMonitor::FlowStats& fs = kv.second;
 
         double dur = fs.timeLastRxPacket.GetSeconds() -
                      fs.timeFirstTxPacket.GetSeconds();
         if (dur <= 0.0) dur = 1.0;
 
         double throughput = fs.rxBytes * 8.0 / dur / 1e6; // Mbps
         double meanDelay  = (fs.rxPackets > 0)
                             ? fs.delaySum.GetMilliSeconds() / (double)fs.rxPackets
                             : 0.0;
         double dropRatio  = (fs.txPackets > 0)
                             ? (double)(fs.txPackets - fs.rxPackets) /
                               (double)fs.txPackets
                             : 0.0;
 
         std::ostringstream srcDst;
         srcDst << t.sourceAddress << "→" << t.destinationAddress;
 
         statOut << std::left
                 << std::setw(8)  << kv.first
                 << std::setw(22) << srcDst.str()
                 << std::setw(14) << std::fixed << std::setprecision(2) << throughput
                 << std::setw(14) << std::fixed << std::setprecision(3) << meanDelay
                 << std::setw(14) << std::fixed << std::setprecision(4) << dropRatio
                 << std::setw(12) << fs.txPackets
                 << std::setw(12) << fs.rxPackets
                 << "\n";
 
         totalThroughput += throughput;
         totalDelay      += meanDelay;
         totalDropRatio  += dropRatio;
         flowCount++;
     }
 
     if (flowCount > 0)
     {
         totalDelay     /= flowCount;
         totalDropRatio /= flowCount;
     }
 
     statOut << std::string(96, '-') << "\n";
     statOut << "Variant: " << variant << "\n";
     statOut << "Total Throughput : " << totalThroughput << " Mbps\n";
     statOut << "Mean Delay       : " << totalDelay      << " ms\n";
     statOut << "Mean Drop Ratio  : " << totalDropRatio  << "\n";
     statOut << "Flows counted    : " << flowCount << "\n";
     statOut.close();
 
     // ── CSV summary (for easy side-by-side comparison) ────────────────────────
     std::string csvFile = "summary-" + variant + ".csv";
     bool        csvNew  = !std::ifstream(csvFile).good();
     std::ofstream csvOut(csvFile, std::ios::app);
     if (csvNew)
         csvOut << "variant,numFlows,bottleneckBw,bottleneckDly,queueSize,"
                   "totalThroughputMbps,meanDelayMs,meanDropRatio\n";
     csvOut << variant << ","
            << numFlows << ","
            << bottleneckBw << ","
            << bottleneckDly << ","
            << queueSize << ","
            << totalThroughput << ","
            << totalDelay << ","
            << totalDropRatio << "\n";
     csvOut.close();
 
     // ── Console summary ───────────────────────────────────────────────────────
     std::cout << "\n====== " << variant << " Results ======\n";
     std::cout << "  Total Throughput : " << totalThroughput << " Mbps\n";
     std::cout << "  Mean Delay       : " << totalDelay      << " ms\n";
     std::cout << "  Mean Drop Ratio  : " << totalDropRatio  << "\n";
     std::cout << "  Stats written to : " << statFile << "\n\n";
 
     // ── Cleanup ───────────────────────────────────────────────────────────────
     Simulator::Destroy();
 
     for (auto* s : g_cwndStreams)
     {
         if (s)
         {
             s->close();
             delete s;
         }
     }
     g_queueStream.close();
 
     return 0;
 }


//  # Run all three variants
// ./ns3 run "ctcp-comparison --variant=Reno"
// ./ns3 run "ctcp-comparison --variant=Veno"
// ./ns3 run "ctcp-comparison --variant=Compound"