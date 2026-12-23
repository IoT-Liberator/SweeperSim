// SPDX-License-Identifier: Apache-2.0
//! POSE has no timestamp of its own. Bracket positions with timed AP messages
//! and resolve the first sample on the 200 ms grid before publishing the run.
use super::Map;
use std::collections::VecDeque;

#[derive(Default)]
pub(super) struct Clock {
    count:u64,low:Option<f64>,high:Option<f64>,last:Option<f64>,
    latest:Option<u64>,pending:VecDeque<(u64,f64,f64)>,
}

impl Clock {
    pub fn consume(&mut self,line:&str,map:&mut Map)->Option<()> {
        const STEP:f64=0.2;
        let mut words=line.split_ascii_whitespace();
        let kind=words.next()?;
        let get=|key:&str|words.clone().filter_map(|s|s.split_once('=')).find(|p|p.0==key)?
            .1.parse::<f64>().ok().filter(|v|v.is_finite());
        if kind=="POSE"{
            let (x,y,_)=(get("x")?,get("y")?,get("yaw")?);
            let n=self.count;self.count+=1;
            if self.latest.is_none(){
                if let Some(t)=self.last{
                    let bound=t-STEP*(n+1) as f64;
                    self.low=Some(self.low.map_or(bound,|p|p.max(bound)));
                }
            }
            self.latest=Some(n);
            if self.pending.len()==256{self.pending.pop_front();}
            self.pending.push_back((n,x,y));
        }else{
            let t=match kind {
                "CORE"=>get("virtual")?,
                "MAP"=>get("t")?,
                s if s.starts_with("ROBOT_MAP_")=>get("t")?,
                _=>return Some(()),
            };
            if let Some(n)=self.latest.take(){
                let bound=t-STEP*n as f64;
                self.high=Some(self.high.map_or(bound,|p|p.min(bound)));
            }
            self.last=Some(t);
        }
        if let (Some(a),Some(b))=(self.low,self.high){
            let grid=|t:f64|((t+0.0015)/STEP).floor();
            if grid(a)+1.==grid(b){
                let origin=grid(b)*STEP;
                for (n,x,y) in self.pending.drain(..){map.remember(origin+n as f64*STEP,x,y);}
            }
        }
        Some(())
    }
}
