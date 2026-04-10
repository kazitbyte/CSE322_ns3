#ifndef TCP_COMPOUND_MOD_H
#define TCP_COMPOUND_MOD_H

#include "tcp-congestion-ops.h"
#include "tcp-socket-base.h"
#include "tcp-rate-ops.h"
#include "ns3/data-rate.h"
#include "ns3/traced-value.h"

namespace ns3 {

class TcpCompoundModified : public TcpCongestionOps
{
public:
  static TypeId GetTypeId (void);
  TcpCompoundModified ();
  TcpCompoundModified (const TcpCompoundModified& sock);
  virtual ~TcpCompoundModified ();

  virtual std::string GetName () const override;
  virtual Ptr<TcpCongestionOps> Fork () override;

  virtual void IncreaseWindow (Ptr<TcpSocketState> tcb, uint32_t segmentsAcked) override;
  virtual uint32_t GetSsThresh (Ptr<const TcpSocketState> tcb,
                                uint32_t bytesInFlight) override;
  virtual bool HasCongControl () const override;
  virtual void CongControl (Ptr<TcpSocketState> tcb,
                            const TcpRateOps::TcpRateConnection& rc,
                            const TcpRateOps::TcpRateSample& rs) override;
  virtual void SetRateOps (Ptr<TcpRateOps> rateOps) override;
  virtual void PktsAcked (Ptr<TcpSocketState> tcb,
                          uint32_t segmentsAcked,
                          const Time& rtt) override;
  virtual void CongestionStateSet (Ptr<TcpSocketState> tcb, 
                                   TcpSocketState::TcpCongState_t newState) override;

private:
  void UpdateDwnd (Ptr<TcpSocketState> tcb);
  void UpdateAdaptiveGains (double queueEstimate, double bandwidthError);
  void UpdateBandwidthModel (Ptr<TcpSocketState> tcb, const TcpRateOps::TcpRateSample& rs);
  uint32_t ComputeModelWindow (Ptr<const TcpSocketState> tcb) const;
  double Clamp (double value, double low, double high) const;

private:
  double   m_dwnd;       // delay-based window
  double   m_baseRtt;    // minimum RTT seen
  double   m_srtt;       // smoothed RTT
  double   m_rttVar;     // smoothed RTT variation
  double   m_lastQueue;  // previous queue estimate
  double   m_queueTrend; // EWMA of queue growth

  double   m_alpha;      // base increase gain
  double   m_beta;       // base decrease factor
  double   m_zeta;       // base decrease gain
  double   m_gamma;      // queue threshold
  double  m_k;          // dwnd increase index
  double   m_alphaCurrent; // adaptive increase gain
  double   m_betaCurrent;  // adaptive decrease factor
  double   m_zetaCurrent;  // adaptive delay decrease gain
  double   m_bwError;      // normalized delivery-rate estimation error
  
  uint32_t m_lowWnd;     // low window threshold
  uint32_t m_ackedSegments; // number of segments acked since last loss event
  uint32_t m_cwndAtRttStart ; // congestion window at the beginning of an RTT, used for calculating the increase amount
  DataRate m_bandwidthEstimate; // BBR-style delivery-rate estimate
  DataRate m_maxBandwidth;      // recent peak bandwidth estimate
  Ptr<TcpRateOps> m_rateOps;    // rate sampler injected by TcpSocketBase
};

} // namespace ns3

#endif /* TCP_COMPOUND_MOD_H */
