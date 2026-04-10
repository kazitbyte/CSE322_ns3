#ifndef TCP_COMPOUND_H
#define TCP_COMPOUND_H

#include "tcp-congestion-ops.h"
#include "tcp-socket-base.h"
#include "ns3/traced-value.h"

namespace ns3 {

class TcpCompound : public TcpCongestionOps
{
public:
  static TypeId GetTypeId (void);
  TcpCompound ();
  TcpCompound (const TcpCompound& sock);
  virtual ~TcpCompound ();

  virtual std::string GetName () const override;
  virtual Ptr<TcpCongestionOps> Fork () override;

  virtual void IncreaseWindow (Ptr<TcpSocketState> tcb, uint32_t segmentsAcked) override;
  virtual uint32_t GetSsThresh (Ptr<const TcpSocketState> tcb,
                                uint32_t bytesInFlight) override;
  virtual void PktsAcked (Ptr<TcpSocketState> tcb,
                          uint32_t segmentsAcked,
                          const Time& rtt) override;
  virtual void CongestionStateSet (Ptr<TcpSocketState> tcb, 
                                   TcpSocketState::TcpCongState_t newState) override;

private:
  void UpdateDwnd (Ptr<TcpSocketState> tcb);

private:
  double   m_dwnd;       // delay-based window(bytes)
  double   m_baseRtt;    // minimum RTT seen(seconds)
  double   m_srtt;       // smoothed RTT(seconds)

  double   m_alpha;      // increase gain -- 1/8
  double   m_beta;       // decrease factor -- 1/2
  double   m_zeta;       // delay triggered decrease gain -- 1/2
  double   m_gamma;      // queue threshold -- 30
  uint32_t m_lowWnd;     // low window threshold -- 41
  double   m_k;          // binomial increase exponent -- 3/4


  // Per-RTT tracking

  uint32_t m_ackedSegments; // ACKs accumulated this RTT, number of segments acked since last loss event

  uint32_t m_cwndAtRttStart;// cwnd at start of RTT (to detect RTT boundary)

};

} // namespace ns3

#endif /* TCP_COMPOUND_H */
